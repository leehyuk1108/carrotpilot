"""Negotiated ssikssik V3 over USB. Keep WIP-FR's full modeld IPC and legacy USB client."""
import contextlib
import json
import logging
import math
import os
import time

import numpy as np

from openpilot.common import jetson_models as choices
from openpilot.selfdrive.modeld.jetlink.contracts import contract_id, validate_model_spec
from openpilot.selfdrive.modeld.jetlink.inputs import finite
from openpilot.selfdrive.modeld.jetlink.mac import PreparationDeferred, PreparationTransport
from openpilot.selfdrive.modeld.jetlink.selection import check_loaded
from jetlink import protocol as P
from jetlink.client import EngineMissing, JetlinkClient, _as_bytes
from jetlink.transport.base import LinkError

log = logging.getLogger('carrot.jetlink')

# ssikssik/ssikssik-pilot 35df95efd, jetlink_repo/jetlink/{client,protocol}.py
NAV_MAP, REUSE_MAP = 1 << 4, 1 << 5


def usb_hello(version, msg_type, obj):
  if version == 3 and msg_type == P.Msg.HELLO_REQ:
    return {**obj, 'client': {**obj['client'], 'ssikssik_n16': 1, 'ssik_n16': 1}}
  return obj


class OrinClient(JetlinkClient):
  orin_v3 = False
  wanted = None  # sha256 of the model being set up
  want_hidden = False  # modeld reads it in the reply to this frame (link.WANT_HIDDEN)
  _last_map = None

  @property
  def skip_hidden(self):
    # The server keeps the history of these models. Only Parallax and the raw outputs in a log need it.
    return self.orin_v3 and not self.want_hidden and not os.getenv('SEND_RAW_PRED')

  def _dispatch(self, msg):
    if self.wanted is not None and msg.msg_type == P.Msg.ENGINE_RESP:
      # The reply to ENGINE_REQ is matched by its number and clears this None. What comes before it is news of the model before,
      # which the server may still be building or dropping after a new HELLO (start_over).
      sha = json.loads(bytes(msg.payload)).get('sha256')
      if self._engine_state is None or sha not in (None, self.wanted):
        log.warning('ignoring engine state for %s (we want %s)', str(sha)[:16], self.wanted[:16])
        return
    super()._dispatch(msg)
    if self.orin_v3 and msg.msg_type == P.Msg.ENGINE_RESP and (self._engine_state or {}).get('state') == 'need_upload':
      raise EngineMissing('Jetson requested a local model')

  def _upload(self, onnx_path, nbytes, chunk):
    if self.orin_v3:
      if not 0 < chunk <= 4 << 20:
        raise LinkError('Invalid Orin upload chunk size')
      if onnx_path.stat().st_size != nbytes:
        raise LinkError('Orin upload file size changed')
    super()._upload(onnx_path, nbytes, chunk)

  def infer_begin(self, warped, packed, frame_id=0, reset=False, want_state=False, deadline=None):
    if not self.orin_v3 or self.spec is None or 'nav_map' not in self.spec.input_shapes:
      return super().infer_begin(warped, packed, frame_id, reset, want_state, deadline)
    if self.dead or self._protocol_version() != 3:
      raise LinkError('V3 navigation session unavailable')
    # IPC carries 12 scalars, float pixels and 47 guidance values. V3 carries
    # 59 floats followed by an optional byte map.
    data = np.frombuffer(_as_bytes(packed, self.spec.packed_nbytes, 'packed'), np.float32)
    pixels = data[12:-47]
    if pixels.size != 65536 or not (pixels.min() >= 0 and pixels.max() <= 255):
      raise LinkError('Invalid Orin navigation input')
    return self.infer_begin_map(warped, data[:12], data[-47:], pixels.astype(np.uint8).tobytes(), frame_id, reset, want_state, deadline)

  def infer_begin_map(self, warped, scalars, guidance, current, frame_id=0, reset=False, want_state=False, deadline=None):
    """current: the road map in bytes, the same object as long as it is the same map."""
    if self.dead or not self.orin_v3 or self._protocol_version() != 3:
      raise LinkError('V3 navigation session unavailable')
    images = _as_bytes(warped, self.spec.warped_nbytes, 'warped')
    if scalars.size != 12 or guidance.size != 47 or len(current) != 65536 or not (finite(scalars) and finite(guidance)):
      raise LinkError('Invalid Orin navigation input')
    reuse = not reset and current == self._last_map
    flags = (P.Flag.RESET_QUEUES if reset else 0) | (P.Flag.WANT_STATE if want_state else 0) | self._hidden_flag()
    flags |= REUSE_MAP if reuse else NAV_MAP
    parts = (P.pack_infer_req(frame_id, flags), images, scalars.tobytes(), guidance.tobytes())
    if not reuse:
      parts += (current,)
    seq = self._next_seq()
    self._infer_started, self._infer_frame_id, self._infer_flags = time.monotonic(), frame_id, flags
    try:
      self.t.send(P.Msg.INFER_REQ, seq, parts, timeout=self.deadline if deadline is None else deadline)
    except LinkError:
      self.dead = True
      raise
    self._last_map = current
    return seq


class Downloads:
  """How long to wait before a choice is downloaded again. A failed new choice waits for the driver, but a model the
  Jetson lost, and one whose cable or park was cut short, is asked for on every connection, and each attempt can cost its
  full size in mobile data. The first cut is free. Choosing again makes a new request, which does not wait."""
  FIRST, LONGEST = 300., 6 * 3600.

  def __init__(self):
    self.failed = {}

  def wait(self, request, now):
    count, since = self.failed.get(request, (0, 0.))
    return max(0., since + min(self.LONGEST, self.FIRST * 2 ** (count - 1)) - now) if count else 0.

  def fail(self, request, now, cut=False):
    self.failed[request] = self.failed.get(request, (-1 if cut else 0, 0.))[0] + 1, now

  def done(self, request):
    self.failed.pop(request, None)


downloads = Downloads()


class DownloadFailed(PreparationDeferred):
  """The model's file did not come. Nothing is wrong with the cable."""


def start_over(client):
  """HELLO again on the same USB session, for another model or another try. Setting the USB up anew instead took the network
  of the display data with it, and the panel at the Jetson went dark at every model change (2026-12-26)."""
  client.orin_v3 = False
  client.wanted = None
  client.spec = client.last_state = client._engine_state = client._last_map = None
  peer = client.hello()
  if not choices.compatible(peer, 'usb'):
    raise LinkError('The Jetson session did not start over')
  return peer


class Builder:
  """A choice that the Jetson does not have yet is made ready beside the present model (builder.py), which goes on driving. The
  server builds it itself only when the builder cannot, for example because this comma cannot log in to the Jetson."""
  GRACE = 25.  # The manager starts it, and it says every second what it does.

  def __init__(self):
    self.request, self.asked, self.since, self.done = None, 0., 0., None

  def has(self, request, known=()):
    # Once it is done the server has the word, also when that does not list the new engine: it builds its own then.
    if request['id'] == self.done or request['sha'] in known:
      return False
    if request['sha'] in choices.held():
      self.done = request['id']
      return False
    now, work = time.monotonic(), choices.work()
    if request['id'] != self.request or now - self.asked > 5:  # Only asked while parked, or for one that the Jetson has
      self.request, self.since = request['id'], now
    self.asked = now
    if work.get('request') == request['id']:
      if work.get('stage') == 'server':
        return False
      self.since = now
    return now - self.since < self.GRACE


builder = Builder()


def needs_switch(loaded=None):
  """loaded: the approved model, which serves the comma now. It has been chosen again instead of another one: nothing has to change."""
  approved, request, _ = choices.selection()
  if request and approved and request['sha'] == approved['sha'] == loaded and choices.approve(request, approved.get('contract'), [loaded]):
    return False
  return request is not None and choices.at_hand(request['sha']) and not builder.has(request)


def cached(peer):
  held = peer.get('cached_models')
  return held if isinstance(held, list) else []


def on_jetson(peer):
  """Engines that it only has to load. The builder may have added one since it said so."""
  return [peer.get('loaded'), *cached(peer), *choices.held()]


def wait_for_choice(client, peer, connected, progress):
  # Keep the USB session alive while waiting for a first choice, a retry,
  # or a parked window: only an engine that the Jetson has is loaded in a
  # drive. Never request an unrelated fallback engine.
  while connected():
    approved, pending, _ = choices.selection()
    known, parked = on_jetson(peer), choices.parked()
    if pending and (builder.has(pending, known) if parked else not choices.at_hand(pending['sha'], known)):
      pending = None
    target = pending or approved
    left = downloads.wait(target['id'], time.monotonic()) if target and target['sha'] not in (peer['loaded'], *cached(peer)) else 0.
    if (approved and approved['sha'] == peer['loaded']) or (target and choices.at_hand(target['sha'], known) and not left):
      return peer
    progress('waiting', None, f'Download failed, trying again in {math.ceil(left / 60)} min' if left else
             'Waiting for a Jetson model selection or park')
    time.sleep(1.)
    state = client.state()
    if isinstance(state, dict) and 'loaded' in state:
      peer = {**peer, 'loaded': state['loaded']}
  raise PreparationDeferred('Jetson disconnected')


def can_forget(client, images, packed):
  """Whether the loaded engine forgets a lane change when the first desire says so (tools/jetlink/jetson_v3/build_model.py). Neither
  its server nor its file is asked, only the engine: afterwards it has to answer as if there never was one. packed: zeros."""
  left, forget = packed.copy(), packed.copy()
  left[3], forget[0] = 1, 1  # The desires come first.

  def answer(*frames):
    for number, values in enumerate(frames):
      output = client.infer(images, values, number, reset=number == 0)
    return np.array(output)
  never = answer(packed, packed, packed)
  asked, told = (float(np.abs(answer(packed, left, then) - never).max()) for then in (packed, forget))
  log.info('Jetson engine: a lane change leaves %.3f, one that it was told to forget %.3f', asked, told)
  return told * 100 < asked


def note_forgetting(sha, can):
  """An engine that cannot is built anew once (builder.py)."""
  before = choices.renewals().get(sha)
  if not can:
    choices.set_held([sha], more=True)  # Its server may have built it only now.
  if can or before is None:
    choices.set_renewal(sha, None if can else '')
  elif before == 'built':
    choices.set_renewal(sha, 'failed')


def prepare_orin(client, peer, connected, progress):
  """Only a parked request, or one for an engine that the Jetson has, may replace the last successfully warmed choice."""
  approved, request, _ = choices.selection()
  known = on_jetson(peer)
  new = request is not None and choices.at_hand(request['sha'], known) and not builder.has(request, known)
  target = request if new else approved
  if not target:
    raise PreparationDeferred('Select a V3 Jetson model in web settings while parked')
  sha = target['sha']
  row = choices.MODELS[sha]
  setup = new or peer.get('loaded') != sha
  stage = 'load'
  last_fraction = None
  last_update = time.monotonic()

  def check():
    if not connected():
      raise PreparationDeferred('Jetson disconnected')
    if setup and not (choices.at_hand(sha, known) if stage in ('load', 'warmup') else choices.parked()):
      # In a drive it is only loaded. The Jetson may find out now that it has to build it after all.
      raise PreparationDeferred('Waiting for park or ignition off')
    if new and choices.read('requested') != request:
      raise PreparationDeferred('Jetson request changed')
    # Keep setup visible even when a long TensorRT step reports no new progress.
    if time.monotonic() - last_update >= 1:
      report(stage, last_fraction)

  def report(phase, fraction=None, message=''):
    nonlocal stage, last_update, last_fraction
    if phase == 'failed':
      return  # The server says why with its next message, and what it was at is what failed.
    stage = phase if phase in ('mirror', 'download', 'verify', 'upload', 'patch', 'parse', 'build', 'load', 'warmup') else 'build'
    if not isinstance(fraction, (float, int)) or not math.isfinite(fraction) or not 0 <= fraction <= 1:
      fraction = None
    last_fraction, last_update = fraction, time.monotonic()
    progress(stage, fraction, row['name'])

  original = client.t
  client.orin_v3 = True
  client.wanted = sha
  client._last_map = None
  from openpilot.selfdrive.modeld.jetlink.orin_download import mirror_url, model_file
  mirror = mirror_url()
  # The Jetson is never asked to fetch a model by itself: its server knows other people's download sites.
  client.t = PreparationTransport(original, check)
  try:
    check()
    report('load')
    args = {'progress': report, 'build_timeout': 900 if setup else 30}
    try:
      spec = client.ensure_engine(sha, row['size'], **args)
    except EngineMissing:
      if not setup or not choices.parked():
        builder.done = None
        raise PreparationDeferred('Jetson cache missing, park before installation') from None
      if client._engine_state.get('sha256') not in (None, sha):
        raise LinkError('Jetson requested a different model') from None
      check()
      report('verify')
      try:
        with choices.download_lock(check):
          path = model_file(row, check, report, mirror=mirror)
      except PreparationDeferred:
        if stage in ('mirror', 'download'):
          downloads.fail(target['id'], time.monotonic(), cut=True)
        raise
      except Exception as exc:
        downloads.fail(target['id'], time.monotonic())
        if new:
          check()
          choices.save('failed', {**request, 'stage': stage})
        raise DownloadFailed(f'Download failed: {type(exc).__name__}: {exc}'[:160]) from exc
      downloads.done(target['id'])
      check()
      report('upload', 0.)
      # ENGINE_REQ already owns the upload slot. Do not send a second
      # request while the server is waiting for UPLOAD_CHUNK.
      client._upload(path, row['size'], int(client._engine_state.get('chunk') or (4 << 20)))
      report('build')
      client._await_ready(900)
      spec = client.spec = client._engine_spec(sha, 4, expected_nbytes=row['size'])
    report('load')
    validate_model_spec(spec, orin_v3=True)
    if spec.sha256 != sha:
      raise ValueError('Orin returned another model')
    fingerprint = contract_id(spec)
    if not new and approved.get('contract') != fingerprint:
      raise ValueError('Approved Orin model contract changed')
    images = np.zeros(spec.warped_shape, np.uint8)
    packed = np.zeros(spec.packed_nelem, np.float32)
    for frame in range(10):
      check()
      report('warmup', frame / 10)
      client.infer(images, packed, frame, reset=True)
    check()
    client.can_forget = can_forget(client, images, packed)
    state = client.state()
    if not isinstance(state, dict) or state.get('loaded') != sha:
      raise ValueError('Jetson did not confirm the warmed model')
    check_loaded(client, state)
    check()
    if new and not choices.approve(request, fingerprint, known):
      raise PreparationDeferred('Jetson request or park state changed')
    with contextlib.suppress(OSError):  # A full disk is no reason to stay without the Jetson.
      note_forgetting(sha, client.can_forget)
  except PreparationDeferred:
    raise
  except Exception:
    if new:
      check()
      choices.save('failed', {**request, 'stage': stage})
    raise
  finally:
    client.t = original
    client.progress_cb = None
    client._should_stop = lambda: False
