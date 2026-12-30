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
import threading
import threading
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
manager_allows_setup, manager_compiles = choices.parked, choices.compiling


@pytest.fixture(autouse=True)
def isolated(tmp_path, monkeypatch):
  monkeypatch.setattr(choices, 'ROOT', tmp_path / 'choice')
  monkeypatch.setattr(choices, 'MIRROR', tmp_path / 'mirror')
  monkeypatch.setattr(choices, 'FILES', tmp_path / 'cache')
  monkeypatch.setattr(choices, 'WORK', tmp_path / 'work.json')
  monkeypatch.setattr(choices, 'RENEW', tmp_path / 'renew.json')
  monkeypatch.setattr(orin.builder, 'has', lambda *_: False)  # What the server prepares itself. test_model_builder.py has the rest.
  monkeypatch.setattr(orin_download, 'CACHE', tmp_path / 'cache')
  monkeypatch.setattr(orin_download, 'mirror_url', lambda: None)
  monkeypatch.setattr(choices, 'parked', lambda: True)
  monkeypatch.setattr(choices, 'compiling', lambda: False)
  monkeypatch.setattr(orin_download, '_open', lambda *_: pytest.fail('unexpected network access'))


class Jetson:
  """Reply to the real Python JetlinkClient with deterministic in-memory V3 messages."""
  protocol_version = 3
  output = None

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
    data = np.zeros(self.spec.output_nelem, np.float32) if self.output is None else self.output
    if self.protocol_version == 3 and not flags & P.Flag.WANT_HIDDEN:
      data = np.delete(data, np.s_[self.spec.output_slices['hidden_state']])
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
  assert len(choices.MODELS) == 45 and len(NAV) == 7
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
    assert manager_compiles() is ('t' in change or 'compile_now' in change)  # also when nobody says


@pytest.mark.parametrize('spec', NAV + [contracts.DEFAULT_SPEC])
def test_select_verify_warm_and_parse(spec):
  choices.schedule(spec.sha256)
  server = Jetson(spec)
  client = prepare(server)
  approved, pending, failure = choices.selection()
  assert approved['sha'] == spec.sha256 and not pending and not failure
  assert len(server.frames) == 10 + 9  # and whether it can forget a lane change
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


@pytest.mark.parametrize('place', [0, 11, 12, 40000, -48, -47, -1])
@pytest.mark.parametrize('value', [np.nan, np.inf, -np.inf])
def test_nothing_else_than_numbers_goes_to_the_jetson(place, value):
  """The daemon relies on this (checked), so that the whole map is looked at once."""
  spec = NAV[0]
  server = Jetson(spec)
  client = orin.OrinClient(server)
  client.spec, client.orin_v3 = spec, True
  packed = np.zeros(spec.packed_nelem, np.float32)
  client.infer(bytes(spec.warped_nbytes), packed)
  packed[place] = value
  with pytest.raises(LinkError):
    client.infer_begin(bytes(spec.warped_nbytes), packed, 1)
  for outside in (-1, 256):
    packed[:] = 0
    packed[12 + 40000] = outside
    with pytest.raises(LinkError):
      client.infer_begin(bytes(spec.warped_nbytes), packed, 1)
  assert len(server.frames) == 1


def test_a_reply_is_read_at_once_and_in_two_where_memory_is_short():
  link = daemon.CarrotTransport.__new__(daemon.CarrotTransport)
  daemon.CarrotTransport._prepare(link, '/nowhere', None)
  replies = [P.HEADER_SIZE + P.INFER_RESP_SIZE + spec.output_nbytes - 65536 for spec in NAV]  # without the hidden state
  assert 16 * 1024 < max(replies) < link._read_size == link.read_chunk == 32 * 1024
  assert link._shrink('_read_size') and link._read_size == 16 * 1024  # what the kernel always finds
  assert not link._shrink('_read_size') and link._read_size == 16 * 1024


@pytest.mark.parametrize('spec', NAV)
def test_hidden_state_stays_on_the_jetson(spec, monkeypatch):
  """64 KB less in every reply. The other outputs keep their places, and a log of the raw ones still gets them all."""
  server = Jetson(spec)
  server.output = np.arange(1, spec.output_nelem + 1, dtype=np.float32)
  client = orin.OrinClient(server)
  client.spec, client.orin_v3 = spec, True
  hidden = spec.output_slices['hidden_state']
  images, packed = bytes(spec.warped_nbytes), bytes(spec.packed_nbytes)
  output = client.infer(images, packed)
  assert server.reply.payload.nbytes == P.INFER_RESP_SIZE + spec.output_nbytes - 65536
  assert not output[hidden].any() and output.dtype == np.float32
  np.testing.assert_array_equal(np.delete(output, np.s_[hidden]), np.delete(server.output, np.s_[hidden]))
  with monkeypatch.context() as patch:
    patch.setenv('SEND_RAW_PRED', '1')
    np.testing.assert_array_equal(client.infer(images, packed, 1), server.output)
  assert not client.infer(images, packed, 2)[hidden].any()
  client.want_hidden = True  # Parallax reads them in this frame
  np.testing.assert_array_equal(client.infer(images, packed, 2), server.output)
  client.want_hidden = False
  assert not client.infer(images, packed, 2)[hidden].any()

  server.output = np.append(server.output, np.float32(0))  # not the size of this model's outputs
  with pytest.raises(LinkError):
    client.infer(images, packed, 3)
  assert client.dead


def test_a_caller_with_the_features_of_its_own_still_gets_them():
  spec = contracts.DEFAULT_SPEC
  assert 'prev_feat' in spec.packed_shapes
  server = Jetson(spec)
  server.output = np.arange(1, spec.output_nelem + 1, dtype=np.float32)
  client = orin.OrinClient(server)
  client.spec, client.orin_v3 = spec, True
  np.testing.assert_array_equal(client.infer(bytes(spec.warped_nbytes), bytes(spec.packed_nbytes)), server.output)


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
  choices.set_held([])
  choices.schedule(NAV[1].sha256)
  monkeypatch.setattr(choices, 'parked', lambda: False)
  assert not orin.needs_switch()
  server = Jetson(NAV[0])
  with pytest.raises(mac.PreparationDeferred):
    prepare(server)
  assert not server.requests
  prepare(server, {**PEER, 'loaded': NAV[0].sha256})
  assert len(server.requests) == 1 and choices.selection()[1]['sha'] == NAV[1].sha256


def driving_with(monkeypatch, *held):
  """The first model drives, another one is chosen away from P. held: what the Jetson only has to load."""
  choices.schedule(NAV[0].sha256)
  prepare(Jetson(NAV[0]))
  choices.set_held([spec.sha256 for spec in held])
  choices.schedule(NAV[1].sha256)
  monkeypatch.setattr(choices, 'parked', lambda: False)


def test_a_drive_changes_to_a_model_that_the_jetson_has(monkeypatch):
  driving_with(monkeypatch, NAV[0], NAV[1])
  assert orin.needs_switch()
  peer = {**PEER, 'loaded': NAV[0].sha256, 'cached_models': [NAV[0].sha256, NAV[1].sha256]}
  assert orin.wait_for_choice(NS(state=lambda: pytest.fail('waited')), peer, lambda: True, lambda *a: pytest.fail('waited')) is peer
  server = Jetson(NAV[1])
  prepare(server, peer)
  assert len(server.requests) == 1 and choices.read('approved')['sha'] == NAV[1].sha256 and not orin.needs_switch()


def test_a_drive_goes_back_to_the_approved_model_when_the_chosen_one_fails(monkeypatch):
  driving_with(monkeypatch, NAV[0], NAV[1])
  with pytest.raises((LinkError, ValueError)):
    prepare(Jetson(NAV[1], fault='nan'))
  approved, pending, failure = choices.selection()
  assert approved['sha'] == NAV[0].sha256 and pending is None and failure['sha'] == NAV[1].sha256
  peer = {**PEER, 'loaded': NAV[1].sha256, 'cached_models': [NAV[0].sha256, NAV[1].sha256]}
  assert orin.wait_for_choice(None, peer, lambda: True, lambda *a: pytest.fail('waited')) is peer
  server = Jetson(NAV[0])
  prepare(server, peer)  # only loaded, so it does not wait for park
  assert len(server.requests) == 1


@pytest.mark.parametrize('stage', ['parse', 'patch', 'build', 'compile'])
def test_nothing_is_built_in_a_drive(monkeypatch, stage):
  """The Jetson finds out only now that its engine is of no use."""
  driving_with(monkeypatch, NAV[0], NAV[1])
  server = Jetson(NAV[1])
  ensure = orin.OrinClient.ensure_engine

  def build(self, *args, progress=None, **kwargs):
    progress('load', 0., '')
    progress(stage, 0., '')
    self.t.recv(timeout=.1)
    return ensure(self, *args, progress=progress, **kwargs)
  monkeypatch.setattr(orin.OrinClient, 'ensure_engine', build)
  with pytest.raises(mac.PreparationDeferred, match='park'):
    prepare(server)
  assert choices.read('approved')['sha'] == NAV[0].sha256 and choices.selection()[1]['sha'] == NAV[1].sha256  # and it is built in park


def test_nothing_changes_in_a_drive_while_the_comma_compiles(monkeypatch):
  driving_with(monkeypatch, NAV[0], NAV[1])
  monkeypatch.setattr(choices, 'compiling', lambda: True)
  assert not orin.needs_switch() and not choices.approve(choices.read('requested'), 'x', [NAV[1].sha256])
  server = Jetson(NAV[0])
  prepare(server, {**PEER, 'loaded': NAV[0].sha256})  # the approved one goes on
  assert choices.read('approved')['sha'] == NAV[0].sha256


def test_a_drive_takes_the_model_that_is_loaded_already_though_nobody_lists_it(monkeypatch):
  driving_with(monkeypatch)
  prepare(Jetson(NAV[1]), {**PEER, 'loaded': NAV[1].sha256, 'cached_models': []})
  assert choices.read('approved')['sha'] == NAV[1].sha256


def test_a_drive_notes_that_the_jetson_could_not_load_it(monkeypatch):
  """Its server says so twice: as a step, and with the reason."""
  driving_with(monkeypatch, NAV[0], NAV[1])

  def fail(self, *args, progress=None, **kwargs):
    progress('load', 0., '')
    progress('failed', 1., 'CUDA out of memory')
    self._should_stop()
    raise LinkError('CUDA out of memory')
  monkeypatch.setattr(orin.OrinClient, 'ensure_engine', fail)
  with pytest.raises(LinkError):
    prepare(Jetson(NAV[1]))
  approved, pending, failure = choices.selection()
  assert approved['sha'] == NAV[0].sha256 and pending is None and (failure['sha'], failure['stage']) == (NAV[1].sha256, 'load')


def test_nothing_is_downloaded_or_sent_in_a_drive_for_an_engine_that_is_gone(monkeypatch):
  driving_with(monkeypatch, NAV[0], NAV[1])
  monkeypatch.setattr(orin_download, 'model_file', lambda *a, **k: pytest.fail('downloaded'))
  server = Jetson(NAV[1], missing=True)
  orin.builder.done = choices.selection()[1]['id']
  with pytest.raises(mac.PreparationDeferred, match='cache missing'):
    prepare(server)
  assert not server.chunks and not choices.read('failed') and orin.builder.done is None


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


def test_models_come_only_from_the_mirror_from_comma_or_from_us(monkeypatch):
  asked = []
  monkeypatch.setattr(orin_download, 'lfs_resolve', lambda endpoint, pointer, **_: asked.append(endpoint) or f'{endpoint}/{pointer.oid}')
  hosts = {}
  for row in choices.MODELS.values():
    urls = list(orin_download.sources(row, lambda: None))
    hosts[row['name']] = len(urls)
    for url in urls:
      assert url.startswith(('https://huggingface.co/commaai/', 'https://huggingface.co/buckets/commaai/', 'https://gitlab.com/commaai/')) or (
        row['nav'] and url == f"https://github.com/leehyuk1108/carrotpilot/releases/download/extra-files-1/{row['sha']}.onnx")
  # What neither comma nor we publish has no other source, so a mirror that is away means waiting, not another person's server.
  assert [name for name, count in hosts.items() if not count] == ['N16 KR v5', 'LS2 Nav L10B', 'ETCW Driving']
  assert [hosts[name] for name in ('N16 KR v8', 'N16 KR T6w5 (v9)', 'LS2 Nav v2 A0', 'Springbok NOO v8')] == [1] * 4
  assert {m['name'] for m in choices.MODELS.values() if m.get('release')} == {'N16 KR v8', 'N16 KR T6w5 (v9)', 'LS2 Nav v2 A0', 'Springbok NOO v8'}


def test_a_model_only_the_mirror_has_needs_an_enrolled_comma(monkeypatch):
  monkeypatch.setattr(choices.jetlink_status, '_snapshot', lambda: (0, {}, {}, {}))
  gone = lambda: [m['name'] for m in choices.web_status()['models'] if m.get('unavailable')]  # noqa: E731
  assert gone() == ['N16 KR v5', 'LS2 Nav L10B', 'ETCW Driving']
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
        joining.small_runs, joining.ready, joining.join_allowed, joining.in_park = 3, True, True, True
        joining.orin_stopped = True
        joining.connection = NS(future=NS(done=lambda: True, result=lambda: local))
        joining.warp = lambda *a: np.zeros(spec.warped_shape, np.uint8)
        joining.warp.timings = (0., 0., 0.)
        monkeypatch.setattr(model, 'SWITCH_TIME', 2.)
        monkeypatch.setattr(model, 'SEND_TIME', 2.)
        monkeypatch.setattr(joining, '_still_disengaged', lambda: True)
        inputs = {'desire_pulse': np.zeros(8, np.float32), 'traffic_convention': [1, 0], 'action_t': [.2, .3]}
        assert joining.run({}, {}, inputs, False)['plan'].shape == (1, 33, 15)
        assert joining.active and joining.spec == spec
        assert local.timings == [20000, 3, 20003]
        # Parallax beside it: begin() while the Jetson has the frame, and this frame alone brings the hidden state
        hidden = spec.output_slices['hidden_state']
        server.output = np.ones(spec.output_nelem, np.float32)
        steps = []
        joining.parallax = NS(wanted=True, begin=lambda: steps.append(len(server.frames)), reset=lambda: steps.append('reset'),
                              received=lambda result: steps.append(bool(result[hidden].all())))
        joining.run({}, {}, inputs, False)
        assert steps[-1] is True and len(steps) == 2 and struct.unpack_from('<II', server.frames[-1])[1] & P.Flag.WANT_HIDDEN
        joining.parallax.wanted = False
        joining.run({}, {}, inputs, False)
        assert len(steps) == 2 and not struct.unpack_from('<II', server.frames[-1])[1] & P.Flag.WANT_HIDDEN
        joining.parallax.wanted, server.output = True, None
        server.fault = fault
        assert joining.run({}, {}, inputs, False) == {'fallback': True}
        assert not joining.active and joining.client is None and resets == [True] and not joining.output_valid
        assert steps[-1] == 'reset'
    finally:
      stop.set()
      if local is not None:
        local.close()
    if fault == 'contract':
      task.result(timeout=2)
    else:
      with pytest.raises(LinkError):
        task.result(timeout=2)


class Engine(Jetson):
  """One whose answers show a lane change for as long as it remembers one. kind: how it takes the first desire."""
  kind = 'new'

  def send(self, kind, seq, parts, timeout=None):
    if kind == P.Msg.INFER_REQ:
      request = b''.join(parts)
      flags, = struct.unpack_from('<I', request, 4)
      desire = np.frombuffer(request, np.float32, 8, 8 + self.spec.warped_nbytes)
      if flags & P.Flag.RESET_QUEUES or desire[0] and self.kind in ('new', 'nearly'):
        self.asked = .02 if desire[0] and self.kind == 'nearly' else 0.
      if desire[3] and self.kind != 'deaf':
        self.asked = 1.
      self.output = np.full(self.spec.output_nelem, .5 + self.asked, np.float32)
    super().send(kind, seq, parts, timeout)


@pytest.mark.parametrize('spec', NAV[:1] + [contracts.DEFAULT_SPEC], ids=['navigation', 'other'])
@pytest.mark.parametrize('kind', ['new', 'old', 'nearly', 'deaf'])
def test_only_an_engine_that_forgets_a_lane_change_is_asked_to(monkeypatch, spec, kind):
  if spec.sha256 not in choices.MODELS:
    monkeypatch.setitem(choices.MODELS, spec.sha256, {'sha': spec.sha256, 'name': 'other', 'size': spec.nbytes, 'nav': False})
  choices.schedule(spec.sha256)
  server = Engine(spec)
  server.kind = kind
  assert prepare(server).can_forget is (kind == 'new')
  assert choices.renewals() == ({} if kind == 'new' else {spec.sha256: ''})
  said = [np.frombuffer(frame, np.float32, 8, 8 + spec.warped_nbytes) for frame in server.frames]
  assert sum(desire[0] for desire in said) == 1 and sum(desire[3] for desire in said) == 2


def test_an_engine_is_built_anew_once_as_long_as_the_comma_runs():
  sha = NAV[0].sha256
  for found, before, after in ((False, None, ''), (False, '', ''), (False, 'built', 'failed'), (False, 'failed', 'failed'),
                               (True, 'failed', None), (True, 'built', None), (True, None, None)):
    choices.set_renewal(sha, before)
    choices.set_held([])
    orin.note_forgetting(sha, found)
    assert choices.renewals().get(sha) == after and choices.held() == ([] if found else [sha])  # The server may have built it just now.


@pytest.fixture
def local_link(monkeypatch):
  """jetlinkd as it serves modeld, with a Jetson that keeps what it gets."""
  from openpilot.selfdrive.modeld.jetlink import link
  stop = Event()
  monkeypatch.setattr(daemon, 'host_attached', lambda: not stop.is_set())
  monkeypatch.setattr(daemon, 'update_affinity', lambda: None)
  monkeypatch.setattr(daemon, 'publish', lambda *a, **kw: None)
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', NS(Params=lambda: NS()))
  logs = NS(event=lambda *a, **kw: None, warning=lambda *a: None, exception=lambda *a: None)
  monkeypatch.setitem(sys.modules, 'openpilot.common.swaglog', NS(cloudlog=logs))
  monkeypatch.setitem(sys.modules, 'openpilot.common.runtime_diagnostics', NS(RuntimeDiagnostics=lambda *a: NS(record=lambda **kw: None)))
  spec = NAV[-1]
  choices.schedule(spec.sha256)
  server = Jetson(spec)
  client = prepare(server)
  with tempfile.TemporaryDirectory(dir='/tmp') as root, socket.socket(socket.AF_UNIX) as listener, ThreadPoolExecutor(1) as pool:
    listener.settimeout(.05)
    listener.bind(root + '/modeld')
    listener.listen(1)
    task = pool.submit(daemon._serve_local, listener, client, PEER, None, NS(sent=lambda _: None))
    try:
      yield NS(link=link, server=server, spec=spec, orin=client, connect=lambda: link.Client(root + '/modeld', timeout=2))
    finally:
      stop.set()
    task.result(timeout=2)


def test_modeld_hears_whether_the_engine_can_forget(local_link):
  for can in (False, True):
    local_link.orin.can_forget = can
    client = local_link.connect()
    assert client.can_forget is can
    client.close()


@pytest.mark.parametrize('split', [True, False])
def test_the_jetson_gets_the_same_with_the_map_apart(local_link, monkeypatch, split):
  link, server, spec = local_link.link, local_link.server, local_link.spec
  client, direct = local_link.connect(), Jetson(spec)
  plain = orin.OrinClient(direct)
  plain.spec, plain.orin_v3 = spec, True
  assert client.split_map
  client.split_map = split
  sent, send_parts = [], link.send_parts
  monkeypatch.setattr(link, 'send_parts', lambda sock, *parts, **kw: sent.append(sum(memoryview(p).nbytes for p in parts)) or send_parts(sock, *parts, **kw))
  rng = np.random.default_rng(3)
  packed = np.zeros(spec.packed_nelem, np.float32)
  before = len(server.frames)
  #        a map, the same, another, none, none, one again after a reset
  changes = [1, 0, 1, 2, 0, 1, 0]
  for frame, change in enumerate(changes, 1):
    images = rng.integers(0, 256, spec.warped_shape, dtype=np.uint8)
    packed[:12], packed[-47:] = rng.random(12), rng.random(47)
    if change:
      packed[12:-47] = rng.integers(0, 256, 65536) if change == 1 else 0
    for reset in (False, True) if frame == 6 else (frame == 1,):
      client.infer(images, packed, frame, reset=reset)
      plain.want_hidden = False
      plain.infer(images, packed, frame, reset=reset, want_state=frame % 20 == 0)
      images[:] = 0  # modeld may use its own at once for something else
  assert server.frames[before:] == direct.frames[-len(changes) - 1:]
  if split:
    assert sent == [link.REQUEST.size + spec.warped_nbytes + 59 * 4 + 65536 * new for new in (1, 0, 1, 1, 0, 1, 0, 0)]
  else:
    assert set(sent) == {link.REQUEST.size + spec.warped_nbytes + spec.packed_nbytes}
  client.close()


@pytest.mark.parametrize('flags,extra', [(8, 65536), (4, -4), (4 | 8, 0), (4, 0), (4 | 16, 0)])
def test_a_wrong_request_ends_the_connection_and_not_jetlinkd(local_link, flags, extra):
  """A map without the short form, a wrong size, no map yet, an unknown flag."""
  link, spec = local_link.link, local_link.spec
  client, before = local_link.connect(), len(local_link.server.frames)
  size = spec.warped_nbytes + 59 * 4 + extra
  link.send_parts(client.sock, link.REQUEST.pack(1, flags, 0), bytes(size))
  client.deadline = time.monotonic() + 2
  with pytest.raises(ConnectionError):
    client.result(1)
  assert len(local_link.server.frames) == before
  client.close()
  again = local_link.connect()  # and the next modeld is served
  assert again.infer(np.ones(spec.warped_shape, np.uint8), np.zeros(spec.packed_nelem, np.float32), 1, True).size == spec.output_nelem
  again.close()


@pytest.mark.parametrize('place,value', [(12 + 40000, np.nan), (12, -1), (-48, 256), (0, np.inf), (-1, np.nan)])
def test_modeld_hands_over_no_map_that_is_none(local_link, place, value):
  client = local_link.connect()
  images, packed = np.zeros(local_link.spec.warped_shape, np.uint8), np.zeros(local_link.spec.packed_nelem, np.float32)
  client.infer(images, packed, 1, reset=True)
  packed[place] = value
  with pytest.raises(ValueError, match='invalid'):
    client.submit(images, packed, 2)
  packed[place] = 0
  assert client.infer(images, packed, 2).size == local_link.spec.output_nelem  # nothing of it was sent
  client.close()


def test_live_switch_only_when_parked_and_disengaged(monkeypatch, tmp_path):
  monkeypatch.setattr(model, 'MODEL_STATUS', tmp_path / 'status')
  monkeypatch.setattr(model, 'state', lambda: {'transport': 'usb', 'peer': PEER, 'state': 'ready', 'switch_pending': True})
  choices.schedule(NAV[0].sha256)
  calls = []
  j = model.JoiningModel.__new__(model.JoiningModel)
  j.phase_enabled, j.client, j.spec, j.active = False, NS(orin_v3=True, close=lambda: calls.append('close')), NAV[2], True
  j.small = NS(reset=lambda: calls.append('reset'))
  j.error, j.nav_input_status, j.small_runs, j.joined, j.beside = '', {}, 20, True, False

  class State(dict):
    pass

  sm = State(carState=NS(standstill=True, vEgo=0., steeringPressed=False, gearShifter='park'),
             selfdriveState=NS(enabled=True, active=True), carControl=NS(enabled=False, latActive=False, longActive=False))
  sm.valid = sm.alive = dict.fromkeys(sm, True)
  sm.recv_time = dict.fromkeys(sm, time.monotonic())
  j.next_status = 0
  j.update(sm, None)
  assert j.active and not calls and not j.in_park  # modeld.LiveSwitch does not ask while openpilot is engaged
  sm['selfdriveState'].enabled = sm['selfdriveState'].active = False
  j.next_status = 0
  j.update(sm, None)
  assert j.in_park and j.active and not j.ready and not calls and j.chosen() == choices.read('requested')['id']
  j.leave()
  assert calls == ['close', 'reset'] and not j.active and j.small_runs == 0
  assert not j.ready and j.client is None and not j.beside


def moving_join(monkeypatch, tmp_path, *, v_ego=8., enabled=False):
  """A V3 model that became ready after the car had driven off, and everything that ran, in order."""
  from openpilot.selfdrive.modeld.jetlink import link
  monkeypatch.setattr(model, 'MODEL_STATUS', tmp_path / 'status')
  monkeypatch.setattr(model, 'FAULT', tmp_path / 'fault')
  monkeypatch.setattr(model, 'state', lambda: {'transport': 'usb', 'peer': PEER, 'state': 'ready'})
  monkeypatch.setattr(model.jetson_models, 'compatible', lambda *_: True)
  monkeypatch.setitem(sys.modules, 'openpilot.common.swaglog', NS(cloudlog=NS(warning=lambda *a: None, exception=lambda *a: None)))
  monkeypatch.setattr(model, 'parse_outputs', lambda parser, spec, result: 'external')
  calls = []
  output = np.ones(link.SPEC.output_nelem, np.float32)
  client = NS(orin_v3=True, spec=link.SPEC, timings=(0, 0, 0), close=lambda: calls.append('close'))
  client.submit = lambda images, packed, frame, reset, source_sof, within=None: (
    calls.append(('submit', frame, reset)), setattr(client, 'within', within))
  client.ready = lambda wait=0.: not client.late
  client.late, client.deadline = False, float('inf')
  client.result = lambda frame, ready: calls.append(('result', frame)) or output.copy()
  client.infer = lambda images, packed, frame, reset, source_sof: calls.append(('infer', frame, reset)) or output
  monkeypatch.setattr(model, 'ClientConnection', lambda: NS(future=NS(done=lambda: True, result=lambda: client), close=lambda: None))
  small = NS(run=lambda *a: calls.append('small') or 'local', reset=lambda: calls.append('reset'))
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.modeld.parse_model_outputs', NS(Parser=lambda: None))
  monkeypatch.setitem(sys.modules, 'openpilot.system.hardware', NS(HARDWARE=NS(get_device_type=lambda: 'mici')))
  monkeypatch.setattr(model, 'make_warp_inputs', lambda: None)
  j = model.JoiningModel(small, 1344, 760)
  j.small_runs, j.warp = 3, lambda *a: None
  j.warp.timings = (0., 0., 0.)

  class State(dict):
    pass

  sm = State(carState=NS(standstill=v_ego == 0, vEgo=v_ego, steeringPressed=False, gearShifter='drive' if v_ego else 'park'),
             selfdriveState=NS(enabled=enabled, active=enabled),
             carControl=NS(enabled=enabled, latActive=enabled, longActive=enabled))
  sm.valid = sm.alive = dict.fromkeys(sm, True)
  inputs = {'desire_pulse': np.zeros(8, np.float32), 'traffic_convention': [1, 0], 'action_t': [.2, .3]}
  # what comes over the sockets while a frame runs; the frame has read its own messages before
  sm.sock = {k: k for k in sm}
  sm.newest, sm.invalid = {k: sm[k] for k in sm}, set()
  monkeypatch.setitem(sys.modules, 'openpilot.cereal', NS(messaging=NS(
    recv_one_or_none=lambda k: None if sm.newest[k] is None else NS(valid=k not in sm.invalid, **{k: sm.newest[k]}))))

  def frame(prepare_only=False):
    sm.recv_time = dict.fromkeys(sm, time.monotonic())
    j.next_status = 0
    j.update(sm, NS(timestamp_sof=0, frame_id=7))
    return j.run({}, {}, inputs, prepare_only)
  return j, sm, frame, calls


def test_first_join_of_a_moving_car_fills_its_history_before_it_drives(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  for i in range(model.WARM_FRAMES):
    assert frame() == 'local' and not j.active and j.beside
    # the internal result waits for nothing: a reply is read with the next frame, and only the first starts from nothing
    assert calls[-2:] == [('submit', i + 1, i == 0), 'small'] and (i == 0 or calls[-3] == ('result', i))
    assert model.SEND_TIME - .015 < j.client.within <= model.SEND_TIME and (j.next_status == 0) == (i == 0)  # the renderer is told at once
  assert j.views['prev_feat'].all()
  assert frame() == 'external' and j.active and j.joined and not j.beside
  last = model.WARM_FRAMES + 1  # this one waits for its own reply, and has the internal result as well
  assert calls[-4:] == [('result', last - 1), ('submit', last, False), 'small', ('result', last)] and 'close' not in calls
  sm['selfdriveState'].enabled = sm['carControl'].latActive = True
  assert frame() == 'external' and calls[-1] == ('infer', last + 1, False)  # once joined it stays


def test_the_model_forgets_a_lane_change_with_the_next_frame(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  desires = []

  class Warp:
    timings = (0., 0., 0.)

    def __call__(self, bufs, transforms, fill):
      fill()
      desires.append(j.views['desire'].tolist())
  j.warp = Warp()
  for _ in range(model.WARM_FRAMES):
    frame()
    assert not j.desire_clearable and not j.clear_desire_history()  # The internal one drives.
  assert frame() == 'external' and not j.desire_clearable and not j.clear_desire_history()  # an engine that cannot
  j.client.can_forget = True
  inputs = next(cell.cell_contents for cell in frame.__closure__ if isinstance(cell.cell_contents, dict) and 'desire_pulse' in cell.cell_contents)
  inputs['desire_pulse'][3] = 1
  frame()
  frame()
  assert j.desire_clearable and j.clear_desire_history()
  inputs['desire_pulse'][3] = 0
  frame()
  frame()
  left, forget, nothing = [0., 0., 0., 1., 0., 0., 0., 0.], [1.] + [0.] * 7, [0.] * 8
  assert desires[-4:] == [left, nothing, forget, nothing] and not any(map(any, desires[:-4]))
  # Another one is asked for at once. A server that keeps the history would drop it with the step that says forget.
  for keeps, waits in ((True, 4), (False, 0)):
    j.spec = replace(j.spec, input_shapes={'desire_pulse': (1, 33, 8)} if keeps else {'state_desire_q': (132, 1, 8)})
    inputs['desire_pulse'][:] = 0
    frame()
    assert j.clear_desire_history()
    inputs['desire_pulse'][4] = 1
    for _ in range(7):
      frame()
    right = [[0.] * 4 + [1.] + [0.] * 3 if i == waits else nothing for i in range(7)]
    right[0] = [1.] + right[0][1:]
    assert desires[-7:] == right
  # The link fails in the very frame that says it: the internal model takes over, and it was never asked.
  assert j.clear_desire_history()
  j.client.infer = lambda *a, **kw: 1 / 0
  assert frame() == 'local' and calls[-2:] == ['reset', 'small'] and not j.active and not j.clear_desire_history()


@pytest.mark.parametrize('name, field', [
  ('selfdriveState', 'enabled'), ('selfdriveState', 'active'), ('carControl', 'latActive'), ('carControl', 'longActive')])
def test_engaging_during_the_frame_that_switches_keeps_the_internal_model(monkeypatch, tmp_path, name, field):
  """Codex 2026-12-26: the driver engaged 12 ms into it, and the first frames of openpilot changed the model."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  for _ in range(model.WARM_FRAMES):
    frame()
  sm.newest[name] = NS(**{**vars(sm[name]), field: True})
  assert frame() == 'local' and calls[-1] == ('result', model.WARM_FRAMES + 1) and not j.active and not j.joined
  sm[name] = sm.newest[name]
  assert frame() == 'local' and j.client is None and j.output_valid and not (tmp_path / 'fault').exists()


@pytest.mark.parametrize('message', [None, 'invalid'])
def test_no_newer_message_is_no_permission(monkeypatch, tmp_path, message):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  for _ in range(model.WARM_FRAMES):
    frame()
  if message:
    sm.invalid.add('carControl')
  else:
    sm.newest['carControl'] = None
  assert frame() == 'local' and not j.active and j.client is not None
  sm.invalid.clear()
  sm.newest['carControl'] = sm['carControl']
  assert frame() == 'external'  # the next frame asks again


def test_parallax_works_between_the_question_and_the_reply(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  j.parallax = NS(wanted=False, state='off', begin=lambda: calls.append('begin'), received=lambda result: calls.append(('received', result.size)),
                  reset=lambda: calls.append('forget'))
  for _ in range(model.WARM_FRAMES + 1):
    frame()
  assert j.active and frame() == 'external' and calls[-1][0] == 'infer'  # off: as without it
  waits = []
  j.client.submit = lambda images, packed, frame, reset, source_sof, hidden: calls.append(('submit', frame, hidden))
  j.client.ready = lambda wait=0.: waits.append(wait) or True
  j.parallax.wanted, j.parallax.state, j.client.deadline = True, 'ready', time.monotonic() + .1
  assert frame() == 'external' and json.loads((tmp_path / 'status').read_text())['parallax'] == 'ready'
  n = model.WARM_FRAMES + 3
  assert calls[-4:] == [('submit', n, True), 'begin', ('result', n), ('received', j.spec.output_nelem)] and 0 < waits[0] <= .1
  j.client.deadline = time.monotonic() - 1  # begin() took too long, and the reply is there
  assert frame() == 'external' and waits[-1] < 0 and calls[-1][0] == 'received'
  j.client.ready = lambda wait=0.: False
  assert frame() == 'local' and calls[-1] == 'small' and 'forget' in calls and calls[-3:].count('begin') == 0 and not j.active


def test_a_late_reply_costs_the_external_model_a_frame_and_not_the_internal_one(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  frame()
  waits = []
  j.client.ready = lambda wait=0.: waits.append(wait) or False
  warm = j.warm
  for _ in range(3):
    assert frame() == 'local'
  assert waits == [model.COLLECT_TIME] * 3 and calls.count('small') == 4  # nothing is sent on top of it
  assert [c for c in calls if c[0] == 'submit'] == [('submit', 1, True)]
  j.client.ready = lambda wait=0.: True
  assert frame() == 'local' and calls[-3:] == [('result', 1), ('submit', 2, True), 'small']  # the Jetson forgets it as well
  assert warm == j.warm == model.WARM_FRAMES and j.reset  # and its history begins again
  assert frame() == 'local' and calls[-2] == ('submit', 3, False) and j.warm == warm - 1
  j.client.ready, j.client.deadline = lambda wait=0.: False, time.monotonic() - 1
  assert frame() == 'local' and j.client is None and j.output_valid and not (tmp_path / 'fault').exists()  # none came at all


def test_the_frame_that_switches_waits_only_so_long(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  for _ in range(model.WARM_FRAMES):
    frame()
  waits = []
  j.client.ready = lambda wait=0.: waits.append(wait) or len(waits) != 2
  assert frame() == 'local' and not j.active and 0 < waits[1] <= model.SWITCH_TIME
  assert frame() == 'external'  # it was there with the next frame: no gap


def test_frames_the_jetson_missed_are_no_history(monkeypatch, tmp_path):
  """Codex 2026-12-26: with replies after 105 ms the model took over on every third image of 6 s."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  frame()
  for i in range(3 * model.WARM_FRAMES):
    j.client.ready = lambda wait=0., i=i: i % 3 == 2
    assert frame() == 'local' and not j.active
  j.client.ready = lambda wait=0.: True
  for _ in range(model.WARM_FRAMES - 1):  # the last frame above began a new history
    assert frame() == 'local'
  assert frame() == 'external' and j.active


@pytest.mark.parametrize('broken', ['result', 'parse'])
def test_failure_of_the_first_external_output_is_no_fault(monkeypatch, tmp_path, broken):
  """Codex 2026-12-26: the internal model's outputs were invalid for 5 s, though nothing had used the other one."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  for _ in range(model.WARM_FRAMES):
    frame()
  frame_id = j.frame

  def fails(*a, **k):
    raise ValueError('broken')
  if broken == 'parse':
    monkeypatch.setattr(model, 'parse_outputs', fails)
  else:
    result = j.client.result
    j.client.result = lambda frame, ready: result(frame, ready) if frame == frame_id else fails()
  assert frame() == 'local' and not j.active and not j.joined and j.client is None
  assert j.output_valid and not (tmp_path / 'fault').exists() and 'reset' not in calls


def test_frames_the_camera_dropped_are_no_history(monkeypatch, tmp_path):
  """Codex 2026-12-26: it took over with two pictures 450 ms apart in place of 200."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  frame()
  for _ in range(5):
    frame(prepare_only=True)
    assert calls[-2] == ('submit', j.frame, True) and j.warm == model.WARM_FRAMES and not j.views['prev_feat'].any()
  for _ in range(model.WARM_FRAMES - 1):
    assert frame() == 'local'
  assert frame(prepare_only=True) == 'local' and not j.active  # and it does not switch on one
  for _ in range(model.WARM_FRAMES - 1):
    assert frame() == 'local' and calls[-2] == ('submit', j.frame, False)
  assert frame() == 'external'


def test_the_images_have_a_little_time_even_after_a_slow_warp(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  frame()
  warp = j.warp
  j.warp = lambda *a: time.sleep(model.SEND_TIME)
  j.warp.timings = warp.timings
  assert frame() == 'local' and j.client.within == model.MIN_SEND_TIME and j.client is not None


def test_a_reply_after_the_internal_model_took_too_long_is_not_used(monkeypatch, tmp_path):
  """Codex 2026-12-26: the internal result came after 86 ms, and the reply that had come after 60 took over."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  for _ in range(model.WARM_FRAMES):
    frame()
  run, model_time = j.small.run, model.SWITCH_TIME + .01
  j.small.run = lambda *a: time.sleep(model_time) or run(*a)
  followed = []  # Springbok NOO v8 follows the car with every frame, also with this one (Codex 2026-12-27)
  j.noo = NS(prepare=lambda *a: (True, True), correct=lambda output: output, steer=lambda output: followed.append(output is not None))
  assert frame() == 'local' and not j.active
  assert followed == [True, True]  # that of the frame before and its own
  j.small.run, j.noo = run, None
  assert frame() == 'external'


@pytest.mark.parametrize('beside', [True, False])
def test_the_route_is_looked_at_again_after_the_warp(monkeypatch, tmp_path, beside):
  """Codex 2026-12-27: the camera images may take longer than the car's signals are still good for."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  for _ in range(1 if beside else model.WARM_FRAMES + 1):
    frame()
  assert j.active != beside
  warp = j.warp
  j.warp = lambda *a: calls.append('warp')
  j.warp.timings = warp.timings
  j.noo = NS(prepare=lambda *a: calls.append('prepare') or (True, True), correct=lambda output: output, steer=lambda output: None)
  j.noo.motion = None
  monkeypatch.setattr(model, 'parse_outputs', lambda *a: {})
  del calls[:]
  frame()
  sent = next(i for i, c in enumerate(calls) if c[0] in ('submit', 'infer'))
  assert calls[sent - 2:sent] == ['warp', 'prepare'] and calls.count('prepare') == 1


def test_a_reply_that_becomes_whole_after_its_time_is_not_used(monkeypatch, tmp_path):
  """Codex 2026-12-26: its first bytes after 48 ms, the others after 67, and it took over with the internal result at hand."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  for _ in range(model.WARM_FRAMES):
    frame()
  ready = j.client.ready
  j.client.ready = lambda wait=0.: time.sleep(max(wait, 0.) + .005) or True
  assert frame() == 'local' and not j.active and j.beside
  j.client.ready = ready
  assert frame() == 'external'  # it was late, but no frame is missing


def test_control_that_begins_while_the_messages_are_read(monkeypatch, tmp_path):
  """Codex 2026-12-26: always-on lateral began after carControl had been read, and selfdriveState never says so."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  for _ in range(model.WARM_FRAMES):
    frame()
  off, on = sm['carControl'], NS(enabled=False, latActive=True, longActive=False)
  queue = {'carControl': [off], 'selfdriveState': [sm['selfdriveState']]}

  def receive(k):
    message = queue[k].pop(0) if queue[k] else None
    if k == 'carControl' and message is off:
      queue[k].append(on)
    return None if message is None else NS(valid=True, **{k: message})
  monkeypatch.setitem(sys.modules, 'openpilot.cereal', NS(messaging=NS(recv_one_or_none=receive)))
  assert frame() == 'local' and not j.active


def test_the_map_is_asked_for_and_read_before_the_model_takes_over(monkeypatch, tmp_path):
  from openpilot.selfdrive.navigation import jetlink_demand, map_client
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  frame()
  frame()
  status = json.loads((tmp_path / 'status').read_text())
  assert status['warming'] is True and status['active'] is False
  assert status['nav_uses_passed'] is False and not jetlink_demand.jetlink_uses_passed(tmp_path / 'status', status['updated'] + 1)
  value = {**status, 'nav_model': True}
  (tmp_path / 'status').write_text(json.dumps(value))
  assert jetlink_demand.jetlink_map_demand(tmp_path / 'status', status['updated'] + 1)
  assert not jetlink_demand.jetlink_map_demand(tmp_path / 'status', status['updated'] + 3)
  assert not jetlink_demand.jetlink_uses_passed(tmp_path / 'status', status['updated'] + 1)
  j.noo = NS()  # Springbok NOO v8
  j.next_status = 0
  j.update(sm, NS(timestamp_sof=0, frame_id=7))
  assert jetlink_demand.jetlink_uses_passed(tmp_path / 'status', json.loads((tmp_path / 'status').read_text())['updated'] + 1)
  from openpilot.selfdrive.modeld.jetlink import contracts
  monkeypatch.setattr(contracts, 'navigation_spec', lambda spec: True)
  views = {'nav_map': np.zeros(map_client.MAP_SHAPE), 'navigation': np.zeros(map_client.NAVIGATION_SHAPE)}
  assert map_client._supports(NS(active=False, beside=True, views=views, spec=None))
  assert not map_client._supports(NS(active=False, beside=False, views=views, spec=None))


def test_moving_car_never_changes_its_model_while_openpilot_drives(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path, enabled=True)
  sm['carState'].steeringPressed = True  # touching the wheel is not letting go of the car
  for _ in range(5):
    assert frame() == 'local'
  assert calls == ['small'] * 5 and j.client is None


@pytest.mark.parametrize('state', ['enabled', 'latActive', 'longActive'])
@pytest.mark.parametrize('frames', [0, 10, model.WARM_FRAMES - 1])
def test_engaging_before_the_first_output_keeps_the_internal_model(monkeypatch, tmp_path, state, frames):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  for _ in range(frames + 1):
    assert frame() == 'local'
  setattr(sm['selfdriveState' if state == 'enabled' else 'carControl'], state, True)
  for _ in range(3):
    assert frame() == 'local'
  assert not j.active and not j.joined and j.client is None and calls.count('close') == 1 and calls[-1] == 'small'
  assert not (tmp_path / 'fault').exists() and j.output_valid and 'reset' not in calls  # nothing used it: no fault
  setattr(sm['selfdriveState' if state == 'enabled' else 'carControl'], state, False)
  j.next_join = 0
  assert frame() == 'local' and calls[-2][2] is True  # a new try fills an empty history again


def test_only_the_first_join_may_happen_while_moving(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  j.joined = True  # an external model has driven already and was lost
  for _ in range(5):
    assert frame() == 'local'
  assert calls == ['small'] * 5
  sm['carState'].standstill, sm['carState'].vEgo, sm['carState'].gearShifter = True, 0., 'park'
  assert frame() == 'external' and calls[-3:] == [('submit', 1, True), 'small', ('result', 1)]


def chosen_in_a_drive(monkeypatch, tmp_path, v_ego=8.):
  """An external model drives, and the driver has chosen another one that the Jetson has, away from park."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path, v_ego=v_ego)
  sm['carState'].gearShifter = 'drive'
  monkeypatch.setattr(choices, 'parked', lambda: False)
  for _ in range(model.WARM_FRAMES + 2):
    frame()
  assert j.active and frame() == 'external' and calls[-1][0] == 'infer'
  link = {'transport': 'usb', 'peer': PEER, 'state': 'ready', 'switch_pending': True}
  monkeypatch.setattr(model, 'state', lambda: link)
  choices.schedule(NAV[1].sha256)
  choices.set_held([NAV[1].sha256])
  assert frame() == 'external' and j.active  # nothing changes before modeld has seen to it that nobody engages
  calls.clear()
  return j, sm, frame, calls, link


@pytest.mark.parametrize('v_ego', [8., 0.])
def test_the_chosen_model_joins_a_car_away_from_park_with_a_full_history(monkeypatch, tmp_path, v_ego):
  j, sm, frame, calls, link = chosen_in_a_drive(monkeypatch, tmp_path, v_ego)
  assert j.chosen() == choices.read('requested')['id']
  j.leave()
  assert calls == ['close', 'reset'] and j.client is None and not j.active and j.chosen() is None
  for _ in range(5):
    assert frame() == 'local'  # not back to the one that was just left
  link.update(state='loading')
  del link['switch_pending']
  assert frame() == 'local'
  assert j.output_valid and not (tmp_path / 'fault').exists()  # nothing went wrong
  link['state'] = 'ready'
  outputs = [frame() for _ in range(model.WARM_FRAMES + 3)]
  assert outputs[:model.WARM_FRAMES] == ['local'] * model.WARM_FRAMES and outputs[-1] == 'external' and j.active


def test_nothing_is_chosen_any_more_once_it_is_taken_back(monkeypatch, tmp_path):
  j, sm, frame, calls, link = chosen_in_a_drive(monkeypatch, tmp_path)
  first = j.chosen()
  choices.schedule(NAV[2].sha256)
  assert j.chosen() is None  # that one is not on the Jetson
  choices.schedule(NAV[1].sha256)
  assert j.chosen() not in (None, first)
  choices.schedule(None)
  assert j.chosen() is None and frame() == 'external'


def test_a_parked_car_changes_without_a_wait(monkeypatch, tmp_path):
  j, sm, frame, calls, link = chosen_in_a_drive(monkeypatch, tmp_path, 0.)
  assert not j.in_park
  sm['carState'].gearShifter = 'park'
  assert frame() == 'external' and j.in_park and j.chosen()
  j.leave()
  link.update(state='ready', switch_pending=False)
  assert [frame() for _ in range(4)] == ['local'] * 3 + ['external']


def test_the_present_model_chosen_again_stays(monkeypatch):
  driving_with(monkeypatch, NAV[0], NAV[1])
  choices.schedule(NAV[0].sha256)
  assert not orin.needs_switch(NAV[0].sha256) and choices.selection()[1] is None
  approved = choices.read('approved')
  assert approved['id'] == choices.read('requested')['id'] and approved['contract']
  prepare(Jetson(NAV[0]), {**PEER, 'loaded': NAV[0].sha256})  # and is still the approved one with the next connection
  choices.schedule(NAV[1].sha256)
  assert orin.needs_switch(NAV[0].sha256)


def test_the_chosen_model_joins_a_moving_car_also_after_the_link_was_lost(monkeypatch, tmp_path):
  j, sm, frame, calls, link = chosen_in_a_drive(monkeypatch, tmp_path)
  j.client.infer = lambda *a, **k: (_ for _ in ()).throw(TimeoutError())
  assert frame() == 'local' and not j.output_valid and j.joined and j.client is None
  j.fault_until = j.next_join = 0.
  link.update(switch_pending=False, sha256=j.spec.sha256)
  assert frame() == 'local' and not j.rolling  # the same one waits for a stop, as before
  link.update(sha256=NAV[1].sha256)
  assert frame() == 'local' and j.rolling


def test_a_parked_car_joins_at_once_as_before(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path, v_ego=0.)
  assert frame() == 'external' and calls == [('submit', 1, True), 'small', ('result', 1)] and j.active
  assert frame() == 'external' and calls[-1] == ('infer', 2, False)


def test_a_car_that_stands_in_drive_fills_the_history_first(monkeypatch, tmp_path):
  """Codex 2026-12-31: its first output drove, and with the next frame somebody could engage."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path, v_ego=0.)
  sm['carState'].gearShifter = 'drive'
  assert [frame() for _ in range(model.WARM_FRAMES)] == ['local'] * model.WARM_FRAMES and frame() == 'external'


@pytest.mark.parametrize('name, field', [('selfdriveState', 'enabled'), ('carControl', 'latActive')])
def test_engaging_a_standing_car_during_the_frame_that_switches(monkeypatch, tmp_path, name, field):
  """Codex 2026-12-26: only a moving car asked again."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path, v_ego=0.)
  sm.newest[name] = NS(**{**vars(sm[name]), field: True})
  assert frame() == 'local' and not j.active and not j.joined
  sm[name] = sm.newest[name]
  assert frame() == 'local' and j.client is None and j.output_valid and not (tmp_path / 'fault').exists()


@pytest.mark.parametrize('broken', ['no reply', 'parse'])
def test_first_failure_of_a_standing_car_is_no_fault(monkeypatch, tmp_path, broken):
  """Codex 2026-12-26: the internal model's outputs were invalid for 5 s, though nothing had used the other one."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path, v_ego=0.)

  def fails(*a, **k):
    raise ValueError('broken')
  if broken == 'parse':
    monkeypatch.setattr(model, 'parse_outputs', fails)
    assert frame() == 'local'
  else:
    client = model.ClientConnection().future.result()
    client.late, client.deadline = True, 0.
    assert frame() == 'local'
  assert not j.active and not j.joined and j.client is None
  assert j.output_valid and not (tmp_path / 'fault').exists() and 'reset' not in calls


def test_a_car_that_drives_off_before_the_switch_needs_the_history(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path, v_ego=0.)
  client = model.ClientConnection().future.result()
  client.late = True
  assert frame() == 'local' and j.beside
  client.late = False
  sm['carState'].standstill, sm['carState'].vEgo = False, 1.
  for _ in range(model.WARM_FRAMES - 1):
    assert frame() == 'local'
  assert frame() == 'external'


def test_failure_beside_the_internal_model_is_no_fault(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  assert frame() == 'local'

  def lost(frame, ready):
    raise ConnectionError('unplugged')
  j.client.result = lost
  assert frame() == 'local'
  assert j.client is None and not j.active and j.error == 'unplugged' and j.next_join > time.monotonic() + 4
  assert not (tmp_path / 'fault').exists() and j.output_valid


def test_old_vehicle_messages_stop_a_moving_join(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  sm.recv_time = dict.fromkeys(sm, time.monotonic() - 1)
  j.update(sm, NS(timestamp_sof=0))
  assert not j.join_allowed and not j.rolling


def test_kept_warp_is_confirmed_by_its_first_image_beside_the_internal_model(monkeypatch, tmp_path):
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  confirmed, done = [], threading.Event()
  monkeypatch.setattr(model, 'confirm_prepared', lambda key: (confirmed.append(key), done.set()))
  j.warp_kept, j.warp_aside = 'key', True
  assert frame() == 'local' and done.wait(2) and not j.active
  assert frame() == 'local' and confirmed == ['key'] and j.warp_kept is None


@pytest.mark.parametrize('why', ['engaged', 'no connection'])
def test_kept_warp_that_was_not_used_stays_kept(monkeypatch, tmp_path, why):
  """No image of it yet: the next drive must not build it again. It is set aside anew before it is used after all."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path, enabled=why == 'engaged')
  files = []
  monkeypatch.setattr(model, 'background', lambda target, *args: files.append((target, *args)))
  j.warp_kept, j.warp_aside, connect = 'key', True, model.ClientConnection
  if why == 'no connection':
    def gone():
      raise OSError('gone')
    monkeypatch.setattr(model, 'ClientConnection', lambda: NS(future=NS(done=lambda: True, result=gone), close=lambda: None))
  for _ in range(3):
    assert frame() == 'local' and files == [(model.confirm_prepared, 'key')]
  for message in (sm['selfdriveState'], sm['carControl']):
    vars(message).update(dict.fromkeys(vars(message), False))
  monkeypatch.setattr(model, 'ClientConnection', connect)
  j.next_join = 0.
  assert frame() == 'local' and j.client is None  # not before its file is aside
  assert frame() == 'local' and files[1:] == [(model.try_prepared, 'key'), (model.confirm_prepared, 'key')]  # used, and it works
  assert j.beside and j.warp_kept is None


def test_the_file_is_aside_before_the_warp_is_used_again(monkeypatch, tmp_path):
  """Codex 2026-12-26: the second try did not wait for the disk, and a warp that breaks modeld would have been kept."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path)
  moves, disk = [], NS(is_alive=lambda: disk.busy, busy=True)
  monkeypatch.setattr(model, 'background', lambda target, *args: moves.append(target) or disk)
  j.warp_kept, j.warp_aside = 'key', False
  for _ in range(3):
    assert frame() == 'local' and j.client is None and moves == [model.try_prepared]
  disk.busy = False
  assert frame() == 'local' and j.beside and moves == [model.try_prepared, model.confirm_prepared] and j.warp_kept is None


@pytest.mark.parametrize('v_ego', [0., 8.])
def test_a_warp_that_fails_at_once_is_built_anew(monkeypatch, tmp_path, v_ego):
  """Codex 2026-12-26: its file was put back, and the next drive would have read it again."""
  j, sm, frame, calls = moving_join(monkeypatch, tmp_path, v_ego=v_ego)
  files = []
  monkeypatch.setattr(model, 'background', lambda target, *args: files.append(target))

  def broken(*a):
    raise RuntimeError('broken')
  j.warp, j.warp_kept, j.warp_aside = broken, 'key', True
  monkeypatch.setattr(model, 'WarpPreparation', lambda *a: NS(future=NS(done=lambda: False), close=lambda: None))
  assert frame() == 'local' and j.warp is None and j.warp_kept is None and j.output_valid
  assert frame() == 'local' and files == []
