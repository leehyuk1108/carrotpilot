#!/usr/bin/env python3
"""Download, check and compile the selected internal driving model while parked: with the car off, or in P with the
ignition on (manager: offroad_or_parked, system/manager/parked.py).

With the ignition on the driving processes come first. The compiler runs off their cores at the lowest CPU and GPU
priority, first in line for the out-of-memory killer, and stops when memory runs short, the model process starts
dropping frames (or stops publishing), or the car leaves P. A compile stopped for lack of room waits for the next drive
or the ignition off, unless Carrot Web asks to compile now: the manager then stops the models, cameras, recording and
displays while the car stays in P (system/manager/parked.py), and the compile clears the request when it ends.

Nothing here touches the stock model. The compiled artifact is written next to the downloaded ONNX outside the
git checkout and only becomes usable (compiled.json) after the compiler validated it; modeld decides at its next
start (internal_model.select_for_modeld).
"""
from __future__ import annotations

import ctypes
import hashlib
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path
from collections.abc import Callable
from typing import Any

from openpilot.selfdrive.modeld import internal_model as im
from openpilot.selfdrive.modeld.internal_model_onnx import read_metadata
from openpilot.system.manager.parked import COMPILE, asked_by, end_request, ignition_on, read_state, stopped_for

POLL_SECONDS = 2.0
NETWORK_RETRY_SECONDS = 30.0
COMPILE_TIMEOUT_SECONDS = 45 * 60
STATUS_INTERVAL_SECONDS = 1.0
RETRYABLE = {"network", "waiting_offroad", "build", "deferred", "deferred_now", "killed"}
DEFERRED = {"deferred", "deferred_now"}
GONE = re.compile(r"HTTP Error 4(0[1-7]|10)")   # the server's own no, "unavailable": asking again every 30 s would not change it
# In P with the ignition on the driving processes hold their memory (measured onroad: about 0.9-1.4 GB available on a
# comma 4, 0.6-0.9 GB on a comma 3X). Compiling takes about 770 MB more at its peak (RDF on a comma 4, 2026-12-17), and
# selfdrived raises Low Memory below about 360 MB (90% used). So with the ignition on the work stops below
# PARKED_MIN_AVAILABLE_MB, and the compile starts only with room for its peak above that floor; otherwise it waits for
# the ignition to go off (the download and checks are kept).
PARKED_MIN_AVAILABLE_MB = 450
COMPILE_PEAK_MB = 800
PARKED_COMPILE_START_MB = PARKED_MIN_AVAILABLE_MB + COMPILE_PEAK_MB
# modeld's own filtered frame-drop share (modelV2.frameDropPerc, 10 s filter). It refuses to engage above 20%; with the
# ignition on the compile stops once the share rose this much over what it was when the compile started.
PARKED_MAX_FRAME_DROP_RISE = 3.0
PARKED_QCOM_PRIORITY = "15"   # lowest KGSL context priority: modeld (12) is dispatched first
MAX_KILLED_RETRIES = 2
CAR_OFF = {"allowed": True, "started": False, "ignition": False, "parked": False, "drive": None}
COMPILE_NOW_MEMORY_WAIT_S = 20.0   # what compile now stopped takes a moment to hand its memory back
MODELD_DIR = Path(__file__).resolve().parent
QCOM_FLAGS = {"DEV": "QCOM", "IMAGE": "1", "FLOAT16": "1", "NOLOCALS": "1", "JIT_BATCH_SIZE": "0", "OPENPILOT_HACKS": "1"}


class Stop(BaseException):
  """The manager's stop signal. Not an Exception, so no `except Exception` on the way can swallow it."""


class StepError(Exception):
  def __init__(self, code: str, detail: str):
    super().__init__(detail)
    self.code, self.detail = code, detail


def camera_resolutions() -> list[tuple[int, int]]:
  """The road camera resolution of this device: mici (comma 4) or tici/tizi (comma 3/3X)."""
  from openpilot.common.transformations.camera import _ar_ox_fisheye, _os_fisheye
  from openpilot.system.hardware import HARDWARE
  device = HARDWARE.get_device_type()
  if device == "mici":
    return [(_os_fisheye.width, _os_fisheye.height)]
  if device in ("tici", "tizi"):
    return [(_ar_ox_fisheye.width, _ar_ox_fisheye.height)]
  return [(_ar_ox_fisheye.width, _ar_ox_fisheye.height), (_os_fisheye.width, _os_fisheye.height)]


COMPILE_CORE = 7


def compile_core_available() -> bool:
  """Whether the stock build's isolated core can be used. Parked, the comma takes cores 4-7 offline, and the
  manager's processes may not be allowed on it either; then the compiler runs on the allowed cores."""
  try:
    online = Path(f"/sys/devices/system/cpu/cpu{COMPILE_CORE}/online").read_text().strip() == "1"
    return online and COMPILE_CORE in os.sched_getaffinity(0) and Path("/usr/bin/taskset").is_file()
  except (OSError, AttributeError):
    return False


PART_NAME = "patch_part.onnx"


def sha256_file(path: Path) -> str:
  h = hashlib.sha256()
  with path.open("rb") as f:
    while chunk := f.read(1 << 20):
      h.update(chunk)
  return h.hexdigest()


def build_patched(model: im.InternalModel, part: Path, target: Path) -> None:
  """Write the ONNX of a WeightPatch model: the stock ONNX with the copies from the verified part applied. The
  stock ONNX and the result must match their pinned size and sha256, so nothing else is ever compiled."""
  patch = model.patch
  assert patch is not None
  template = im.stock_onnx_path()
  try:
    with template.open("rb") as f:
      data = bytearray(f.read())
  except OSError as e:
    raise StepError("template", f"stock model unreadable: {e}") from e
  if len(data) != patch.template_size or hashlib.sha256(data).hexdigest() != patch.template_sha256:
    raise StepError("template", "the stock model differs from the one this model is built from")
  part_data = part.read_bytes()
  if len(part_data) != patch.part_size or hashlib.sha256(part_data).hexdigest() != patch.part_sha256:
    raise StepError("sha", "patch part sha256 mismatch")
  for dst, src, n in patch.copies:
    if n <= 0 or dst < 0 or src < 0 or dst + n > len(data) or src + n > len(part_data):
      raise StepError("contract", f"patch copy out of range: {dst} {src} {n}")
    data[dst:dst + n] = part_data[src:src + n]
  if len(data) != model.size or hashlib.sha256(data).hexdigest() != model.sha256:
    raise StepError("sha", "patched model sha256 mismatch")
  tmp = target.with_name(target.name + ".tmp")
  try:
    with tmp.open("wb") as f:
      f.write(data)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, target)
  except OSError as e:
    tmp.unlink(missing_ok=True)
    if getattr(e, "errno", None) == 28:
      raise StepError("storage", str(e)) from e
    raise


def _set_parent_death_signal(required: bool = False) -> None:
  # The manager stops this process when the car turns on; the compiler must not outlive it onto the GPU.
  try:
    if ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, signal.SIGKILL) != 0:  # PR_SET_PDEATHSIG
      raise OSError(ctypes.get_errno(), "prctl(PR_SET_PDEATHSIG)")
  except Exception:
    if required:
      raise


PARKED_CORES = {0, 1, 2, 3}


def _parked_child_setup() -> None:
  """The compiler while the ignition is on: off the cores of the control and model processes (4-7), lowest CPU
  priority, and first in line for the out-of-memory killer, so a short squeeze ends the compile and nothing else.
  Any of these failing raises, so Popen fails and the compile waits for the ignition off."""
  _set_parent_death_signal(required=True)
  os.sched_setaffinity(0, PARKED_CORES)
  if os.nice(19) < 19:
    raise OSError("nice 19 not applied")
  with open("/proc/self/oom_score_adj", "w") as f:
    f.write("1000")


def model_frame_drop_perc(wait_s: float = 0.0) -> float | None:
  """modeld's filtered frame-drop share, or None when modeld is not publishing (or messaging is unavailable). wait_s:
  how long to wait for a first message (a fresh subscriber has none yet)."""
  global _model_sm
  try:
    if _model_sm is None:
      from openpilot.cereal import messaging
      _model_sm = messaging.SubMaster(["modelV2"])
    deadline = time.monotonic() + wait_s
    while True:
      _model_sm.update(0 if wait_s <= 0 else 100)
      if _model_sm.alive["modelV2"]:
        return float(_model_sm["modelV2"].frameDropPerc)
      if time.monotonic() >= deadline:
        return None
  except Exception:
    return None


_model_sm = None


def wait_modeld_stopped(deadline: float, check, quiet_s: float = 1.0) -> bool:
  """Compile now: True once no modelV2 arrived for quiet_s (the manager really stopped modeld), False if it still
  publishes at deadline or messaging is unavailable. check() runs between polls (it raises to stop waiting)."""
  try:
    from openpilot.cereal import messaging
    sm = messaging.SubMaster(["modelV2"])  # a fresh subscriber: nothing queued from before
  except Exception:
    return False
  last = time.monotonic()
  while True:
    sm.update(100)
    check()
    now = time.monotonic()
    if sm.updated["modelV2"]:
      last = now
    if now - last >= quiet_s:
      return True
    if now >= deadline:
      return False


def block_path() -> Path:
  return im.status_path().with_name("parked_block.json")


def available_mb() -> float | None:
  try:
    for line in Path("/proc/meminfo").read_text().splitlines():
      if line.startswith("MemAvailable:"):
        return int(line.split()[1]) / 1024.0
  except (OSError, ValueError, IndexError):
    pass
  return None


class Manager:
  def __init__(self, car: Callable[[], dict | None] | None = None, cameras: list[tuple[int, int]] | None = None):
    # car: the manager's parked state (parked.read_state; None when stale). None: the car is off (tools and tests).
    self.car = car
    self._cameras = cameras
    self.child: subprocess.Popen | None = None
    self.stopping = False
    self.stop_waited = False
    self.last_status_write = 0.0
    self.retry_at: dict[int, float] = {}
    self.killed: dict[int, int] = {}
    self.drop_base: float | None = None
    self.ahead: tuple[im.InternalModel, int] | None = None  # working on one of the list, and the selection it began beside
    self.adopted: dict[int, int] = {}   # its own token -> that of the selection, once it is selected while it is worked on

  # --- state -----------------------------------------------------------------------------------------------
  @property
  def cameras(self) -> list[tuple[int, int]]:
    if self._cameras is None:
      self._cameras = camera_resolutions()
    return self._cameras

  def car_state(self) -> dict | None:
    if self.car is None:
      return CAR_OFF
    try:
      return self.car()
    except Exception:
      return None

  def onroad(self) -> bool:
    """The ignition is on (driving processes may be up), or the state is unknown."""
    return ignition_on(self.car_state())

  def allowed(self) -> bool:
    """The car off, or parked in P with the ignition on, as the manager said within the last 2 s. Not while everything
    is stopped for another job: its memory is not free for a compile."""
    state = self.car_state()
    return bool(state and state.get("allowed") and stopped_for(state) in (None, COMPILE))

  # --- deferred to the next drive or the ignition off -----------------------------------------------------------
  def defer(self, detail: str, code: str = "deferred") -> StepError:
    """With the ignition on there was no room to compile: no new attempt until this drive ends (Carrot Web may still
    ask to compile now)."""
    state = self.car_state() or {}
    if state.get("drive") is not None:
      im.write_json(block_path(), {"drive": state["drive"], "detail": detail[:200]})
    return StepError(code, detail)

  def deferred(self) -> bool:
    state = self.car_state()
    if not ignition_on(state):
      block_path().unlink(missing_ok=True)
      return False
    if self.compile_now(state):
      return False
    drive = (state or {}).get("drive")
    return drive is not None and im.read_json(block_path()).get("drive") == drive

  def compile_now(self, state: dict | None = None) -> bool:
    """Carrot Web asked to compile now and the manager stopped the driving models for it (still parked)."""
    state = self.car_state() if state is None else state
    return bool(state and stopped_for(state) == COMPILE and state.get("allowed"))

  def check_continue(self) -> None:
    if self.stopping:
      raise Stop()
    if not self.allowed():
      raise StepError("waiting_offroad", "driving")
    if self.ahead:
      model, token = self.ahead
      selected = im.request_token()
      if selected != token and im.requested_model().id == model.id:
        self.ahead = None   # selected meanwhile: what was begun goes on for the selection
        self.adopted = {-im.CATALOG.index(model): selected}
        im.write_json(im.status_path(), {**im.read_json(im.ahead_status_path()), "token": selected})
        im.write_json(im.ahead_status_path(), {})   # nobody compiles for the list any more
      elif selected != token or im.ahead().get(model.id) != "":
        raise StepError("replaced", "another model was selected, or this one is not wanted any more")
    if self.onroad():
      mb = available_mb()
      if mb is not None and mb < PARKED_MIN_AVAILABLE_MB:
        raise self.defer(f"{mb:.0f} MB available with the ignition on")

  def check_compiling(self, boost: bool) -> None:
    """check_continue, plus with the ignition on: modeld must keep publishing and keep up while the compiler shares
    the GPU (boost: compile now, modeld is stopped on purpose)."""
    self.check_continue()
    if boost:
      if not self.compile_now():
        raise StepError("waiting_offroad", "compile now ended")
    elif self.onroad():
      drop = model_frame_drop_perc()
      if drop is None:
        raise self.defer("modeld stopped publishing while compiling")
      if drop > (self.drop_base or 0.0) + PARKED_MAX_FRAME_DROP_RISE:
        raise self.defer(f"modeld dropping {drop:.1f}% of frames while compiling")

  def status(self, model: im.InternalModel, token: int, phase: str, force: bool = True, **extra: Any) -> None:
    now = time.monotonic()
    if not force and now - self.last_status_write < STATUS_INTERVAL_SECONDS:
      return
    self.last_status_write = now
    token = self.adopted.get(token, token)
    path = im.ahead_status_path() if self.ahead else im.status_path()
    previous = im.read_json(path)
    started = previous.get("started_at") if previous.get("token") == token and previous.get("phase") == phase else None
    im.write_json(path, {
      "model_id": model.id, "sha256": model.sha256, "token": token, "phase": phase,
      "started_at": started or time.time(), "updated_at": time.time(), **extra,
    })

  # --- pipeline --------------------------------------------------------------------------------------------
  def download(self, model: im.InternalModel, token: int) -> Path:
    from openpilot.selfdrive.modeld.big_model import BigModelManifest, _download_model
    target = im.onnx_path(model)
    # A file from an earlier run is hashed again: only the pinned ONNX is ever validated and compiled.
    if target.is_file() and target.stat().st_size == model.size:
      self.status(model, token, "verifying", downloaded_bytes=model.size, total_bytes=model.size)
      if sha256_file(target) == model.sha256:
        return target
      target.unlink()
    patch = model.patch
    if patch is None:
      manifest = BigModelManifest(model_id=model.id, filename=im.ONNX_NAME, size=model.size, sha256=model.sha256, url=str(model.url))
    else:
      manifest = BigModelManifest(model_id=model.id, filename=PART_NAME, size=patch.part_size, sha256=patch.part_sha256, url=str(model.url))

    def progress(_manifest, done: int, total: int) -> None:
      self.check_continue()
      self.status(model, token, "downloading", force=False, downloaded_bytes=done, total_bytes=total)

    def phase(name: str, _manifest) -> None:
      self.status(model, token, name, downloaded_bytes=manifest.size, total_bytes=manifest.size)

    try:
      path = _download_model(manifest, im.model_dir(model), progress_callback=progress, phase_callback=phase)
    except (Stop, StepError):
      raise
    except OSError as e:
      text = str(e)
      if "sha256 mismatch" in text or "size mismatch" in text:
        raise StepError("sha", text) from e
      if getattr(e, "errno", None) == 28 or "not enough free space" in text:
        raise StepError("storage", text) from e
      raise StepError("unavailable" if GONE.search(text) else "network", text) from e
    except Exception as e:
      raise StepError("unavailable" if GONE.search(str(e)) else "network", str(e)) from e
    if patch is not None:
      self.check_continue()
      self.status(model, token, "verifying", downloaded_bytes=manifest.size, total_bytes=manifest.size)
      build_patched(model, path, target)
      path.unlink(missing_ok=True)
    else:
      os.replace(path, target)
    return target

  def validate(self, model: im.InternalModel, token: int, path: Path) -> None:
    self.status(model, token, "validating")
    try:
      # not get_model_metadata: its tinygrad parser runs scalar initializers on the default device (the GPU)
      errors = im.contract_errors(read_metadata(path))
    except Exception as e:
      raise StepError("contract", f"metadata unreadable: {e}") from e
    if errors:
      raise StepError("contract", "; ".join(errors[:6]))

  def compile(self, model: im.InternalModel, token: int, path: Path, stamp: str) -> None:
    from openpilot.common.transformations.model import MEDMODEL_INPUT_SIZE
    from openpilot.selfdrive.modeld.constants import ModelConstants
    out = im.pkl_path(model)
    tmp = out.with_name(out.name + ".tmp")
    tmp.unlink(missing_ok=True)
    im.compiled_path(model).unlink(missing_ok=True)
    frame_skip = ModelConstants.MODEL_RUN_FREQ // ModelConstants.MODEL_CONTEXT_FREQ
    # compile_internal.py runs compile_modeld.py, or compile_modeld_state.py for a model that keeps its history queues
    # inside the ONNX (validate() accepted its layout), and keeps every QCOM kernel's private memory small
    try:
      kind = im.contract_kind(read_metadata(path))
    except Exception as e:
      raise StepError("contract", f"metadata unreadable: {e}") from e
    cmd = [sys.executable, str(MODELD_DIR / "compile_internal.py"), kind,
           "--model-size", "{}x{}".format(*MEDMODEL_INPUT_SIZE),
           "--camera-resolutions", *(f"{w}x{h}" for w, h in self.cameras),
           "--onnx", str(path), "--output", str(tmp), "--frame-skip", str(frame_skip)]
    unchunked = Path(f"{path}.unchunked")   # the compiler's input copy; only its own exit handler removes it
    unchunked.unlink(missing_ok=True)       # left by a compiler killed with its parent
    env = {**os.environ, **QCOM_FLAGS} if Path("/TICI").is_file() else dict(os.environ)
    if asked_by() not in (None, COMPILE):
      raise StepError("waiting_offroad", "making room for another job")
    self.status(model, token, "compiling")
    log_path = im.model_dir(model) / "compile.log"
    started = time.monotonic()
    with log_path.open("w") as log:
      # Checked again right before the compiler starts: the car may have left P during the checks above.
      self.check_continue()
      # Again now that the status says "compiling": an SSD job asks first and looks at the status after that, so one of
      # the two always sees the other.
      if asked_by() not in (None, COMPILE):
        raise StepError("waiting_offroad", "making room for another job")
      parked_on = self.onroad()  # in P with the ignition on: modeld runs on the isolated core
      boost = parked_on and self.compile_now()
      if parked_on:
        deadline = time.monotonic() + COMPILE_NOW_MEMORY_WAIT_S
        if boost:
          # the manager stops the driving models: only compile once modeld is really silent
          if not wait_modeld_stopped(deadline, self.check_continue):
            raise self.defer("modeld kept publishing after compile now stopped it")
        else:
          self.drop_base = model_frame_drop_perc(wait_s=2.0)
          if self.drop_base is None:
            raise self.defer("modeld not publishing, so the compile could not be watched")
        mb = available_mb()
        while boost and (mb is None or mb < PARKED_COMPILE_START_MB) and time.monotonic() < deadline:
          time.sleep(1.0)   # the stopped processes hand their memory back
          self.check_continue()
          mb = available_mb()
        self.check_continue()   # a stop may have landed while waiting above
        mb = available_mb()     # measured last, right before the compiler starts
        if mb is None or mb < PARKED_COMPILE_START_MB:
          have = "unknown" if mb is None else f"{mb:.0f}"
          extra = " even with everything it can do without stopped" if boost else ""
          raise self.defer(f"{have} MB available with the ignition on{extra}, the compile needs {PARKED_COMPILE_START_MB}",
                           "deferred_now" if boost else "deferred")
        env["QCOM_PRIORITY"] = PARKED_QCOM_PRIORITY
      elif compile_core_available():
        cmd = ["taskset", "-c", str(COMPILE_CORE), *cmd]  # the isolated core the stock build also compiles on
      # The loop owns this reference; the signal handler only kills it (self.child), it never clears it.
      try:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, cwd=str(MODELD_DIR),
                                preexec_fn=_parked_child_setup if parked_on else _set_parent_death_signal)
      except (OSError, subprocess.SubprocessError) as e:
        if parked_on:
          raise self.defer(f"compiler limits not applied with the ignition on: {e}") from e
        raise StepError("compile", f"compiler did not start: {e}") from e
      self.child = proc
      try:
        while proc.poll() is None:
          if time.monotonic() - started > COMPILE_TIMEOUT_SECONDS:
            raise StepError("compile", "compiler timed out")
          if parked_on:
            self.check_compiling(boost)
          else:
            self.check_continue()
          time.sleep(1.0)
        code = proc.returncode
      except BaseException:
        self.kill_child()
        tmp.unlink(missing_ok=True)  # stopped mid-compile (left P, ran short of memory): keep nothing half-written
        unchunked.unlink(missing_ok=True)
        raise
      finally:
        self.kill_child()
        self.child = None
    # Stopped or the ignition turned on while it ran: keep nothing half-finished.
    try:
      self.check_continue()
    except (Stop, StepError):
      tmp.unlink(missing_ok=True)
      unchunked.unlink(missing_ok=True)
      if code == -signal.SIGKILL and parked_on and not self.stopping:
        self.defer("compiler killed with the ignition on (out of memory?)")   # the block for this drive, then leave
      raise
    if code != 0:
      tmp.unlink(missing_ok=True)
      unchunked.unlink(missing_ok=True)
      if code == -signal.SIGKILL:   # not by us (that raised above): most likely the out-of-memory killer
        if parked_on:
          raise self.defer("compiler killed with the ignition on (out of memory?)")
        self.killed[token] = self.killed.get(token, 0) + 1
        if self.killed[token] <= MAX_KILLED_RETRIES:
          raise StepError("killed", "compiler killed (out of memory?)")
      tail = log_path.read_text(errors="replace")[-600:].strip().splitlines()
      raise StepError("compile", f"compiler exited {code}: {tail[-1] if tail else ''}")
    # compile_modeld.py already loaded the result back (validate_model_file) inside the child. Loading it again
    # here would allocate GPU buffers in this process, outside what stopping the child cancels.
    try:
      if tmp.stat().st_size <= 8:
        raise OSError("empty compiled model")
    except OSError as e:
      tmp.unlink(missing_ok=True)
      raise StepError("compile", f"compiled model missing: {e}") from e
    os.replace(tmp, out)
    im.write_json(im.compiled_path(model), {
      "sha256": model.sha256, "stamp": stamp, "inputs": im.compile_inputs(stamp), "cameras": [[w, h] for w, h in self.cameras],
      "pkl_size": out.stat().st_size, "compiled_at": time.time(), "seconds": round(time.monotonic() - started, 1),
    })

  def kill_child(self, timeout: float = 10.0) -> None:
    child = self.child
    if child is not None and child.poll() is None:
      child.kill()
      if self.stopping:
        # one 0.5 s wait in all once stopping (signal handler, cleanup and finally all call this)
        timeout = 0.0 if self.stop_waited else min(timeout, 0.5)
        self.stop_waited = True
      try:
        child.wait(timeout=timeout)
      except subprocess.TimeoutExpired:
        pass

  # --- loop --------------------------------------------------------------------------------------------------
  def step(self) -> None:
    boost = self.compile_now()
    try:
      self._step(boost)
    finally:
      if boost:
        end_request(COMPILE)   # done, failed or stopped: the manager starts the driving models again

  def _step(self, boost: bool) -> None:
    request = im.read_json(im.request_path())
    model = im.find(request.get("id")) or im.stock_model()
    token = int(request.get("token") or 0)
    if model.stock:
      if im.read_json(im.status_path()).get("phase") != "stock":
        im.write_json(im.status_path(), {"model_id": model.id, "sha256": model.sha256, "token": token, "phase": "stock",
                                         "updated_at": time.time()})
      self.prepare_ahead(im.current_build_stamp())
      return
    stamp = im.current_build_stamp()
    if stamp and all(im.artifact_problem(model, w, h, stamp) is None for w, h in self.cameras):
      if im.read_json(im.status_path()).get("phase") != "ready" or im.read_json(im.status_path()).get("token") != token:
        self.status(model, token, "ready")
      if model.id in im.ahead():
        im.set_ahead(model, None)
      self.prepare_ahead(stamp)
      return
    previous = im.read_json(im.status_path())
    if previous.get("token") == token and previous.get("phase") == "error":
      if previous.get("error_code") not in RETRYABLE:
        self.prepare_ahead(stamp)
        return
      if time.monotonic() < self.retry_at.get(token, 0) and not (boost and previous.get("error_code") in DEFERRED):
        return
    if not stamp:
      self.status(model, token, "error", error_code="build", detail="modeld build stamp missing")
      return
    deferred = self.deferred()   # the download and checks still run once; only the compile waits
    if deferred and previous.get("token") == token and previous.get("error_code") in DEFERRED:
      return
    try:
      self.check_continue()
      path = self.download(model, token)
      self.check_continue()
      self.validate(model, token, path)
      self.check_continue()
      if deferred:
        if previous.get("token") != token or previous.get("error_code") not in DEFERRED:
          self.status(model, token, "error", error_code="deferred", detail="waiting for the next drive or the ignition off")
        return
      self.compile(model, token, path, stamp)
      self.status(model, token, "ready")
    except StepError as e:
      self.retry_at[token] = time.monotonic() + NETWORK_RETRY_SECONDS
      self.status(model, token, "error", error_code=e.code, detail=e.detail[:500])
      if e.code not in RETRYABLE and im.ahead().get(model.id) == "":
        im.set_ahead(model, e.code)   # it was on the list as well, and would be tried again from there

  def prepare_ahead(self, stamp: str) -> None:
    """The selected model is ready: go on with one that was asked for ahead of time. It ends at once for a new selection."""
    for number, model in enumerate(im.CATALOG):
      problem = im.ahead().get(model.id)
      if problem != "" or not stamp or time.monotonic() < self.retry_at.get(-number, 0):
        continue
      if all(im.artifact_problem(model, w, h, stamp) is None for w, h in self.cameras):
        im.set_ahead(model, None)
        continue
      later = self.deferred()
      if later and im.onnx_path(model).is_file():
        continue   # downloaded; the compile waits for the next drive or the ignition off
      self.ahead, self.adopted = (model, im.request_token()), {}
      try:
        self.check_continue()
        path = self.download(model, -number)
        self.validate(model, -number, path)
        self.check_continue()
        if later:
          raise StepError("deferred", "waiting for the next drive or the ignition off")
        self.compile(model, -number, path, stamp)
        im.set_ahead(model, None)
        self.status(model, -number, "ready")
      except StepError as e:
        if e.code in RETRYABLE:
          self.retry_at[self.adopted.get(-number, -number)] = time.monotonic() + NETWORK_RETRY_SECONDS
        elif e.code != "replaced":
          im.set_ahead(model, e.code)
        self.status(model, -number, "error", error_code=e.code, detail=e.detail[:500])
      finally:
        self.ahead, self.adopted = None, {}
      return

  def adopt_compiled(self) -> None:
    """Models compiled before "inputs" was written (2026-12-26) name only the whole modeld folder of their build. They stay good
    when none of the compiler's files in it changed since; those outside of it never did."""
    stamp = im.current_build_stamp()
    names = [name.rpartition("/")[2] for name in im.COMPILE_INPUTS if name.startswith("selfdrive/modeld/")]

    def files(tree: str) -> str:
      return subprocess.run(["git", "ls-tree", tree, *names], cwd=im.SOURCES.parent, capture_output=True, text=True,
                            timeout=20, check=True, env={**os.environ, "GIT_NO_LAZY_FETCH": "1"}).stdout

    for model in im.CATALOG:
      compiled = im.read_json(im.compiled_path(model))
      old, new = str(compiled.get("stamp") or "").split(":"), stamp.split(":")
      if "inputs" in compiled or len(old) < 3 or len(new) < 3 or old[1:3] != new[1:3]:
        continue
      try:
        same = old[0] == new[0] or files(old[0]) == files(new[0]) != ""
      except (OSError, subprocess.SubprocessError):
        continue   # git no longer has that build: it is compiled again
      if same:
        im.write_json(im.compiled_path(model), {**compiled, "inputs": im.compile_inputs(stamp)})

  def mark_paused(self) -> None:
    """Stopped mid-work (the manager stops this process when the car leaves P): say it resumes when parked."""
    for ahead, path in ((False, im.status_path()), (True, im.ahead_status_path())):
      status = im.read_json(path)
      model = im.find(status.get("model_id"))
      if model is not None and status.get("phase") in ("downloading", "verifying", "validating", "compiling"):
        self.ahead = (model, 0) if ahead else None
        self.status(model, int(status.get("token") or 0), "error", error_code="waiting_offroad", detail="stopped")

  def run(self) -> None:
    try:
      while not self.stopping:
        try:
          self.step()
        except Stop:
          break
        time.sleep(POLL_SECONDS)
    except Stop:
      pass
    self.mark_paused()


def main() -> None:
  try:
    if im.apply_default_once():
      print(f"internal_model_manager: selected {im.DEFAULT_ID} for rollout {im.DEFAULT_ROLLOUT}", flush=True)
  except Exception as e:   # the stock model or the earlier selection stays
    print(f"internal_model_manager: default model rollout failed: {e}", flush=True)
  manager = Manager(read_state)
  try:
    manager.adopt_compiled()
  except Exception as e:   # they are compiled again
    print(f"internal_model_manager: models of the last build: {e}", flush=True)

  def stop(_signum, _frame):
    # Leave at once wherever this lands (a sleep, a stalled download read, hashing): the manager does not wait for
    # this process, and a half-written temporary file is removed here or by the next attempt. Writes that matter are
    # atomic (write_json, os.replace); the download keeps its resumable .part.
    first = not manager.stopping
    manager.stopping = True
    manager.kill_child(timeout=0.5)   # SIGKILL; a child not reaped yet still dies, and with this process (PDEATHSIG)
    if first:
      raise Stop()
  signal.signal(signal.SIGTERM, stop)
  signal.signal(signal.SIGINT, stop)
  try:
    manager.run()
  except Stop:
    manager.mark_paused()
  finally:
    manager.kill_child()


if __name__ == "__main__":
  main()
