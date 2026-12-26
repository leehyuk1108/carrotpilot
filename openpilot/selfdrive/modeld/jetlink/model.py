"""Native camera warp and a guarded switch between local and Jetlink inference."""
from contextlib import suppress
import io
import json
import os
from pathlib import Path
import time

import numpy as np

from openpilot.common import jetson_models
from openpilot.selfdrive.modeld.jetlink.link import ClientConnection, SPEC, FAULT, FAULT_HOLD_SECONDS, state
from openpilot.selfdrive.modeld.jetlink.prepare import WarpPreparation, background, confirm_prepared, try_prepared
from openpilot.selfdrive.modeld.jetlink.contracts import model_name, parse_outputs
from openpilot.selfdrive.modeld.jetlink.inputs import fill_inputs
from openpilot.selfdrive.modeld.model_join import disengaged, fresh_vehicle, may_join

MODEL_STATUS = Path('/dev/shm/carrot-jetlink-model.json')
# A V3 model that joins a moving car runs beside the internal model first: its history starts empty.
WARM_FRAMES = 40  # 2 s
SEND_TIME, MIN_SEND_TIME = .02, .005  # s after the start of a frame: its images are sent, and the internal model has its 30 ms
COLLECT_TIME = .018  # s for the reply to the frame before: an idle Jetson needs up to 64 ms for its first ones (2026-12-26)
SWITCH_TIME = .055  # s after the start of the frame that switches: its whole reply is there, or the next frame tries again
WARM_RETRY = 1.  # s after the driver engaged meanwhile


def make_warp_inputs():
  from tinygrad import Tensor
  transforms = {k: np.eye(3, dtype=np.float32) for k in ('tfm', 'big_tfm')}
  return transforms, {k: Tensor(v, device='NPY').realize() for k, v in transforms.items()}


class Warp:
  def __init__(self, width, height, prepared=None, input_buffers=None):
    started, cpu_started = time.monotonic(), time.thread_time()
    from tinygrad import Device
    from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
    # The local model already uses QCOM explicitly. DEFAULT can still be unset
    # and probe every earlier backend, blocking live inference for hundreds of ms.
    if Device['QCOM'].device != 'QCOM':
      raise RuntimeError('Jetlink camera adapter requires the native QCOM device')
    self.size = get_nv12_info(width, height)[3]
    self.transforms, self.inputs = input_buffers if input_buffers is not None else make_warp_inputs()
    self.blobs = {}
    self.timings = (0., 0., 0.)
    if prepared is not None:
      inputs_ready = time.monotonic()
      from openpilot.selfdrive.modeld.helpers import load_oob
      value = load_oob(io.BytesIO(prepared))
      if value['identity'] != (width, height, self.size, SPEC.sha256):
        raise ValueError('prepared Jetlink warp contract mismatch')
      self.run_warp = value['warp']
      self.init_timings = (inputs_ready - started, time.monotonic() - inputs_ready, time.thread_time() - cpu_started)
      return
    from tinygrad import Tensor, TinyJit
    from openpilot.selfdrive.modeld.compile_modeld import NV12Frame, make_warp
    self.run_warp = TinyJit(make_warp(NV12Frame(width, height, *get_nv12_info(width, height)), 512, 256, SPEC.frame_skip))
    dummy = {k: Tensor(np.zeros(self.size, np.uint8), device='QCOM').realize() for k in ('frame', 'big_frame')}
    for _ in range(3):
      result = self.run_warp(**self.inputs, **dummy).numpy()
      if result.shape != SPEC.warped_shape or result.dtype != np.uint8:
        raise ValueError('unexpected camera warp contract')
    from openpilot.system.hardware import HARDWARE
    from openpilot.selfdrive.modeld.jetlink.warp import validated_warp
    self.run_warp = validated_warp(self.run_warp, NV12Frame(width, height, *get_nv12_info(width, height)),
                                   self.transforms, self.inputs, SPEC.frame_skip, HARDWARE.get_device_type())

  def save_prepared(self, path, width, height):
    from tinygrad import Tensor
    from openpilot.selfdrive.modeld.helpers import dump_oob
    with path.open('wb') as output:
      dump_oob({'identity': (width, height, self.size, SPEC.sha256), 'warp': self.run_warp}, output)
    # Verify serialization before handing the executable to modeld. The existing
    # 27-probe exact GPU validation has already selected the implementation.
    restored = Warp(width, height, path.read_bytes())
    rng = np.random.default_rng(7527)
    frames = {k: Tensor(rng.integers(0, 256, self.size, dtype=np.uint8), device='QCOM').realize() for k in ('frame', 'big_frame')}
    expected = self.run_warp(**self.inputs, **frames).numpy()
    for _ in range(3):
      actual = restored.run_warp(**restored.inputs, **frames).numpy()
      if actual.shape != expected.shape or actual.dtype != expected.dtype or not np.array_equal(actual, expected):
        raise ValueError('prepared Jetlink warp serialization changed pixels')

  def __call__(self, bufs, transforms):
    from tinygrad import Tensor
    started = time.monotonic()
    frames = {}
    for key, arg in (('img', 'frame'), ('big_img', 'big_frame')):
      source = np.frombuffer(bufs[key].data, np.uint8)
      if source.size != self.size:
        raise ValueError('camera layout changed')
      cache_key = (key, source.ctypes.data)
      if cache_key not in self.blobs:
        if len(self.blobs) >= 64:
          self.blobs.clear()
        self.blobs[cache_key] = Tensor.from_blob(source.ctypes.data, (self.size,), dtype='uint8', device='QCOM')
      frames[arg] = self.blobs[cache_key]
    self.transforms['tfm'][:] = transforms['img']
    self.transforms['big_tfm'][:] = transforms['big_img']
    prepared = time.monotonic()
    result = self.run_warp(**self.inputs, **frames)
    submitted = time.monotonic()
    output = result.numpy()
    self.timings = (prepared - started, submitted - prepared, time.monotonic() - submitted)
    return output


class JoiningModel:
  def __init__(self, small, width, height):
    from openpilot.selfdrive.modeld.parse_model_outputs import Parser
    from openpilot.system.hardware import HARDWARE
    self.phase_enabled = HARDWARE.get_device_type() == 'mici'
    self.source_sof = 0
    self.small = small
    self.warp = None
    self.warp_size = (width, height)
    # Keep small NPY-only inputs ready, independent of the local model's buffers.
    self.warp_inputs = make_warp_inputs()
    self.preparation = None
    self.parser = Parser()
    self.client = None
    self.connection = None
    self.active = False
    self.usbgpu = False
    self.vision_input_names = ['img', 'big_img']
    self.packed = np.zeros(SPEC.packed_nelem, np.float32)
    self.spec = SPEC
    self.views = {name: a.reshape(shape) for (name, shape), a in zip(
      SPEC.packed_shapes.items(), np.split(self.packed, np.cumsum(SPEC.packed_sizes[:-1])), strict=True)}
    self.prev_desire = np.zeros(8, np.float32)
    self.frame = 0
    self.join_allowed = False
    self.orin_v3 = False
    self.orin_stopped = False
    self.rolling = False  # the first join, the car moves already and openpilot does not drive
    # An external model has driven since this process started: a link that comes and goes does not switch a moving car's
    # model again. A modeld that had to start anew has nothing to go back to and may join once more, on the same terms.
    self.joined = False
    self.beside = False  # it runs beside the internal model until it may take over
    self.warm = 0  # frames until its history is filled, without a gap
    self.waiting = None  # the frame its reply is due for, and whether that one counts
    self.sm = None
    self.warp_kept = None  # the key of the warp in the cache, until it has worked here
    self.warp_aside = False  # its file is set aside: the next start would build a new one
    self.warp_file = None  # the thread that moves it
    self.next_join = 0.
    self.next_status = 0.
    self.nav_input_status = {}
    self.ready = False
    self.reset = True
    self.error = ''
    self.fault_until = 0.
    self.small_runs = 0
    self.last_slow_log = 0.

  @property
  def output_valid(self):
    return time.monotonic() >= self.fault_until

  def update(self, sm, metadata):
    self.sm = sm
    self.source_sof = metadata.timestamp_sof if self.phase_enabled else 0
    now = time.monotonic()
    messages = {k: sm[k] for k in ('carState', 'selfdriveState', 'carControl')}
    valid = {k: sm.valid[k] and sm.alive[k] for k in messages}
    self.join_allowed = may_join(now, messages, valid, sm.recv_time)
    if now >= self.next_status:
      link = state()
      self.ready = link.get('state') == 'ready'
      self.orin_v3 = (getattr(self.client, 'orin_v3', False) is True or
                      jetson_models.compatible(link.get('peer'), link.get('transport')))
      if self.orin_v3 and link.get('switch_pending') is True and jetson_models.parked():
        self.ready = False
        if self.client is not None and self._stopped(sm):
          with suppress(OSError):
            self.client.close()
          self.client = None
          self.beside = False
          if self.active:
            self._reset_small()
          self.active = False
          self.small_runs = 0
      record = {'active': self.active, 'warming': self.beside, 'ready': self.ready, 'model': model_name(self.spec), 'sha256': self.spec.sha256,
                'nav_model': 'nav_map' in self.spec.input_shapes,
                'error': self.error, 'updated': now, **self.nav_input_status}
      tmp = MODEL_STATUS.with_suffix('.tmp')
      try:
        tmp.write_text(json.dumps(record))
        os.replace(tmp, MODEL_STATUS)
      except OSError:
        from openpilot.common.swaglog import cloudlog
        cloudlog.warning('Jetlink status unavailable; retaining inference and in-memory fault state')
      self.next_status = now + 1
    self.orin_stopped = self.orin_v3 and self._stopped(sm)
    self.rolling = (self.orin_v3 and not self.orin_stopped and not self.joined and
                    fresh_vehicle(now, valid, sm.recv_time) and disengaged(messages))
    if self.orin_v3:
      self.join_allowed = self.orin_stopped or self.rolling

  def _stopped(self, sm):
    # may_join already checked all three message ages. A V3 model may
    # never take over merely because the driver touched the steering wheel.
    return (self.join_allowed and sm['carState'].standstill and abs(sm['carState'].vEgo) < .01
            and disengaged(sm))

  def _reset_small(self):
    if hasattr(self.small, 'reset'):
      self.small.reset()
      return
    # Captured JITs keep buffer identities: clear in place, never replace queues.
    self.small.prev_desire[:] = 0
    for array in self.small.npy.values():
      array[:] = 0
    for name, tensor in self.small.input_queues.items():
      if name.endswith('_q'):
        tensor._buffer().copyin(memoryview(bytearray(tensor.numel() * tensor.dtype.itemsize)))

  def run(self, bufs, transforms, inputs, prepare_only):
    from openpilot.common.swaglog import cloudlog
    if self.preparation is not None and not self.ready:
      self.preparation.close()
      self.preparation = None
    if self.warp is None and self.small_runs >= 3 and self.ready and self.join_allowed and time.monotonic() >= self.next_join:
      try:
        if self.preparation is None:
          cloudlog.warning('Jetlink warp preparation starting after %d internal outputs', self.small_runs)
          self.preparation = WarpPreparation(*self.warp_size)
        if self.preparation.future.done() and (self.preparation.future.exception() is not None or self.preparation.set_aside()):
          prepared, seconds = self.preparation.future.result()
          started = time.monotonic()
          self.warp = Warp(*self.warp_size, prepared=prepared, input_buffers=self.warp_inputs)
          self.warp_kept, self.warp_aside = self.preparation.kept, True
          self.preparation = None
          cloudlog.warning('Jetlink warp prepared in %.3fs; installed in %.3fs', seconds, time.monotonic() - started)
          cloudlog.warning('Jetlink warp install input/restore/cpu seconds: %s', getattr(self.warp, 'init_timings', ()))
      except Exception as exc:
        cloudlog.exception('Jetlink warp preparation failed; retaining internal model')
        if self.preparation is not None:
          self.preparation.close()
          self.preparation = None
        self.error = str(exc)
        self.next_join = time.monotonic() + 30
    if self.connection is not None and not (self.ready and self.join_allowed):
      self.connection.close()
      self.connection = None
    if (self.warp is not None and self.client is None and self.small_runs >= 3 and
        self.ready and self.join_allowed and time.monotonic() >= self.next_join):
      try:
        if self.connection is None:
          self.connection = ClientConnection()
        if self._set_warp_aside(True) and self.connection.future.done():
          self.client = self.connection.future.result()
          self.connection = None
          if getattr(self.client, 'orin_v3', False) is True and not (self.orin_stopped or self.rolling):
            with suppress(OSError):
              self.client.close()
            self.client = None
            raise ValueError('Orin V3 requires a disengaged vehicle, and a stopped one after its first join')
          self.beside = getattr(self.client, 'orin_v3', False) is True
          self.warm = WARM_FRAMES
          self.waiting = None
          self.next_status = 0  # the renderer has the map ready by the time this model takes over
          self.spec = self.client.spec
          self.packed = np.zeros(self.spec.packed_nelem, np.float32)
          self.views = {name: a.reshape(shape) for (name, shape), a in zip(
            self.spec.packed_shapes.items(), np.split(self.packed, np.cumsum(self.spec.packed_sizes[:-1])), strict=True)}
          self.prev_desire[:] = 0
          self.reset = True
      except Exception as exc:
        self.connection = None
        self.error = str(exc)
        self.next_join = time.monotonic() + 5
    if self.warp is not None and self.client is None and self.connection is None:
      self._set_warp_aside(False)  # installed, and not about to be used: nothing is wrong with it
    if self.client is not None and self.beside:
      return self._run_beside(bufs, transforms, inputs, prepare_only)
    if self.client is not None:
      try:
        fill_inputs(self.views, inputs, self.prev_desire)
        self.frame = (self.frame + 1) & 0xFFFFFFFF
        started = time.monotonic()
        images = self._images(bufs, transforms)
        warped = time.monotonic()
        result = self.client.infer(images, self.packed, self.frame, self.reset, source_sof=self.source_sof)
        replied = time.monotonic()
        self.reset = False
        if 'prev_feat' in self.views:
          self.views['prev_feat'][:] = result[self.spec.output_slices['hidden_state']]
        if not self.active:
          self._joined()
        # As in the generic eGPU runtime, run the full recurrent graph for each
        # received pair. Camera gaps still propagate unchanged into pose validity.
        raw = result.copy() if os.getenv('SEND_RAW_PRED') else None
        parsed = parse_outputs(self.parser, self.spec, result)
        if raw is not None:
          parsed['raw_pred'] = raw
        finished = time.monotonic()
        if finished - started > .05 and finished - self.last_slow_log >= 1:
          self.last_slow_log = finished
          cloudlog.warning('Jetlink slow frame %d: warp %.2f (prepare/submit/read %.2f/%.2f/%.2f), '
                           'roundtrip %.2f, parse %.2f ms; server gpu/queue/total %.2f/%.2f/%.2f ms',
                           self.frame, (warped-started)*1000, *(v*1000 for v in self.warp.timings),
                           (replied-warped)*1000, (finished-replied)*1000, *(v/1000 for v in self.client.timings))
        return parsed
      except Exception as exc:
        cloudlog.exception('Jetlink failed; restoring local model')
        self.error = str(exc)
        was_active = self.active
        failed_at = time.monotonic()
        # The first external request can also time out on an old camera pair.
        # IPC validity must carry the fault even if /dev/shm is unavailable.
        self.fault_until = failed_at + FAULT_HOLD_SECONDS
        client = self.client
        self.client = None
        self.active = False
        self.next_join = failed_at + 5
        self.next_status = 0
        try:
          client.close()
        except Exception:
          cloudlog.exception('Jetlink client cleanup failed during native fallback')
        try:
          FAULT.write_text(str(failed_at))
        except OSError:
          cloudlog.exception('Jetlink fault marker unavailable; IPC remains invalid during native fallback')
        if was_active:
          self._reset_small()
    return self._run_small(bufs, transforms, inputs, prepare_only)

  def _set_warp_aside(self, aside):
    """True once its file is where it belongs: ask again with the next frame, the realtime thread does not wait for the disk."""
    if self.warp_file is not None and self.warp_file.is_alive():
      return False
    if self.warp_kept is None or aside == self.warp_aside:
      return True
    self.warp_aside = aside
    self.warp_file = background(try_prepared if aside else confirm_prepared, self.warp_kept)
    return False

  def _images(self, bufs, transforms):
    """The camera images for the external model. The first ones decide whether the next drive may have this warp too."""
    try:
      images = self.warp(bufs, transforms)
    except Exception:
      if self.warp_kept is not None:
        self.warp = self.warp_kept = None  # its file stays aside: build a new one
      raise
    self._set_warp_aside(False)
    self.warp_kept = None
    return images

  def _joined(self):
    from openpilot.common.swaglog import cloudlog
    cloudlog.warning('Jetlink active: %s %s', model_name(self.spec), self.spec.sha256)
    self.active = self.joined = True
    self.beside = False
    self.error = ''
    self.next_status = 0

  def _still_disengaged(self):
    """By messages that came after update() read them at the start of this frame, some 40 ms ago."""
    from openpilot.cereal import messaging
    received: dict = {}
    for _ in range(3):  # until a round brings nothing: which of them says it first depends on who begins to control
      new = {k: m for k in ('carControl', 'selfdriveState') if (m := messaging.recv_one_or_none(self.sm.sock[k])) is not None}
      received.update(new)
      if not new:
        break
    return (len(received) == 2 and all(m.valid for m in received.values()) and
            disengaged({k: getattr(m, k) for k, m in received.items()}))

  def _collect(self, wait):
    """The reply to the frame sent last, or None while it is still due."""
    frame, counts = self.waiting
    if not self.client.ready(wait):
      if time.monotonic() >= self.client.deadline:
        raise TimeoutError('no reply from the Jetson')
      return None
    output = self.client.result(frame, ready=True)
    self.waiting = None
    if not counts:
      return None  # of a history that has been given up
    self.reset = False
    if 'prev_feat' in self.views:
      self.views['prev_feat'][:] = output[self.spec.output_slices['hidden_state']]
    self.warm -= 1
    return output

  def _new_history(self):
    """A frame is missing in it, from the camera or for want of a reply."""
    self.warm, self.reset = WARM_FRAMES, True
    if self.waiting is not None:
      self.waiting = (self.waiting[0], False)
    if 'prev_feat' in self.views:
      self.views['prev_feat'][:] = 0

  def _run_beside(self, bufs, transforms, inputs, prepare_only):
    """Fill the external model's history while the internal model still drives the outputs. A standing car needs none.

    A reply is collected with the next frame, which waits up to COLLECT_TIME for it: nobody is engaged, and with the
    internal model's 30 ms it still ends in time. One that is not whole by then costs the external model that frame, and with
    it the history. The frame that switches waits for its own reply, up to SWITCH_TIME, and has the internal result as well:
    whatever goes wrong or whoever engages until then, that one is used."""
    from openpilot.common.swaglog import cloudlog
    started = time.monotonic()
    error = None
    switch = False
    if not (self.ready and self.join_allowed):
      error = 'the driver engaged, or the link is not ready'
    else:
      try:
        if self.waiting is not None:
          self._collect(COLLECT_TIME)
        if self.waiting is not None or prepare_only:
          self._new_history()
        if self.waiting is None:
          fill_inputs(self.views, inputs, self.prev_desire)
          self.frame = (self.frame + 1) & 0xFFFFFFFF
          images = self._images(bufs, transforms)
          self.client.submit(images, self.packed, self.frame, self.reset, source_sof=self.source_sof,
                             within=max(started + SEND_TIME - time.monotonic(), MIN_SEND_TIME))
          self.waiting = (self.frame, True)
          switch = (self.warm <= 0 or self.orin_stopped) and not prepare_only
      except Exception as exc:
        error = exc
    result = self._run_small(bufs, transforms, inputs, prepare_only)
    if switch and error is None:
      try:
        output = self._collect(started + SWITCH_TIME - time.monotonic())
        if output is not None and time.monotonic() - started <= SWITCH_TIME:  # it may have become whole after its time
          raw = output.copy() if os.getenv('SEND_RAW_PRED') else None
          parsed = parse_outputs(self.parser, self.spec, output)
          if raw is not None:
            parsed['raw_pred'] = raw
          if self._still_disengaged():
            self._joined()
            return parsed
      except Exception as exc:
        error = exc
    if error is not None:
      # Nothing used this model yet: no fault, only another try.
      cloudlog.warning('Jetlink left before its first output: %s', error)
      with suppress(Exception):
        self.client.close()
      self.client = None
      self.beside = False
      self.error = str(error) if isinstance(error, Exception) else ''
      self.next_join = time.monotonic() + (5 if isinstance(error, Exception) else WARM_RETRY)
      self.next_status = 0
    return result

  def _run_small(self, bufs, transforms, inputs, prepare_only):
    result = self.small.run(bufs, transforms, inputs, prepare_only)
    if result is not None:
      # Loading the PKL alone leaves its first execution cold (~0.8 s on C4).
      # Execute the native fallback before allowing an external-model join.
      self.small_runs += 1
    return result
