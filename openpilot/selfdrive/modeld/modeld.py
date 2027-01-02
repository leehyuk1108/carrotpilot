#!/usr/bin/env python3
import gc
import math
import os
import signal
os.environ['GMMU'] = '0' # for usbgpu fast loading, noop for qcom
from tinygrad.tensor import Tensor
import time
import threading
import numpy as np
import openpilot.cereal.messaging as messaging
from openpilot.cereal import car, log
from openpilot.cereal.messaging import PubMaster, SubMaster
from msgq.visionipc import VisionIpcClient, VisionStreamType, VisionBuf
from opendbc.car.car_helpers import get_demo_car_params
from opendbc.car.drive_profiles import has_hyundai_auto_overtake_support
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.modeld.egpu_events import log_event
from openpilot.common.runtime_diagnostics import RuntimeDiagnostics
from openpilot.common.control_io import ControlIO, Tuning
from openpilot.common.params import Params
from openpilot.common.stopping_params import get_stopping_speed
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.car.stock_lane_markings import stock_lane_sample_fresh
from openpilot.selfdrive.carrot.road_view import road_view
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.modeld.device_status import DeviceStatus
from openpilot.selfdrive.controls.lib.desire_lib.model_lane_move import ModelLaneMove
from openpilot.selfdrive.controls.lib.desire_lib.pass_nudge import PassNudge
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, smooth_value, get_curvature_from_plan
from openpilot.selfdrive.controls.lib.longcontrol_bolt_acc_pedal import bolt_acc_pedal_long_actuator_delay
from openpilot.selfdrive.modeld.parse_model_outputs import Parser
from openpilot.selfdrive.modeld.compile_modeld import make_input_queues, WARP_INPUTS, POLICY_INPUTS
from openpilot.selfdrive.modeld import compile_modeld_state
from openpilot.selfdrive.modeld.fill_model_msg import fill_model_msg, fill_driving_model_data, fill_pose_msg, PublishState
from openpilot.common.file_chunker import open_file_chunked
from openpilot.selfdrive.modeld.camera_sync import FrameMeta, receive_camera_pair
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.modeld.signal_shadow import ShadowClient
from openpilot.selfdrive.modeld import internal_model
from openpilot.selfdrive.modeld.helpers import (get_tg_input_devices, load_oob, modeld_pkl_path,
                                                refresh_usbgpu_device_cache, select_vision_streams, usbgpu_compiled_path,
                                                usbgpu_pcie_not_ready, usbgpu_present, wait_for_usbgpu_present)

PROCESS_NAME = "openpilot.selfdrive.modeld.modeld"
SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')
SIMULATION = os.getenv('SIMULATION') == '1'

LAT_SMOOTH_SECONDS = 0.0
LONG_SMOOTH_SECONDS = 0.3
MIN_LAT_CONTROL_SPEED = 0.3
# action 헤드(횡가속도 m/s^2)의 저속 1/v^2 과증폭 방지용 분모 하한(9 km/h) 및 극저속 기하학적 경로(plan) 블렌딩 시작 속도(3.6 km/h)
ACTION_MIN_SPEED = 2.5
ACTION_PLAN_BLEND_START_SPEED = 1.0
USBGPU_MODEL_LOAD_TIMEOUT = 120
USBGPU_DISCOVERY_GRACE_SECONDS = 5.0
USBGPU_DISCOVERY_POLL_INTERVAL = 0.1
USBGPU_INIT_ATTEMPTS = 6
USBGPU_PRECOMPILED_INIT_ATTEMPTS = 2
USBGPU_INIT_RETRY_INTERVAL = 2.0
USBGPU_TMUX_ERROR_REASON = "egpu_error"


def queue_usbgpu_error_tmux(params: Params, context: str) -> bool:
  """Request one tmux capture without replacing another pending diagnostic."""
  try:
    pending_reason = params.get("CarrotException")
    if isinstance(pending_reason, bytes):
      pending_reason = pending_reason.decode("utf-8", errors="ignore")
    if pending_reason in (None, ""):
      params.put("CarrotException", USBGPU_TMUX_ERROR_REASON)
      cloudlog.warning(f"queued {USBGPU_TMUX_ERROR_REASON} tmux capture: {context}")
      return True
    if pending_reason == USBGPU_TMUX_ERROR_REASON:
      return True
    cloudlog.warning(
      f"did not replace pending CarrotException={pending_reason!r} with "
      f"{USBGPU_TMUX_ERROR_REASON}: {context}"
    )
  except Exception:
    cloudlog.exception(f"failed to queue {USBGPU_TMUX_ERROR_REASON} tmux capture: {context}")
  return False


def get_lat_smooth_seconds_dynamic(model_output: dict[str, np.ndarray],
                                   base_lat_smooth_seconds: float) -> tuple[float, float, float]:
  if base_lat_smooth_seconds <= 0.0:
    return 0.0, 0.0, 0.0

  try:
    y_std_1s = float(model_output['plan_stds'][0, 10, Plan.POSITION, 1])
  except Exception:
    y_std_1s = 0.0

  extra_smooth_seconds = float(np.interp(y_std_1s, [0.15, 0.25], [0.0, base_lat_smooth_seconds * 2]))

  dynamic_lat_smooth_seconds = float(np.clip(base_lat_smooth_seconds + extra_smooth_seconds, 0.0, 0.60))

  return dynamic_lat_smooth_seconds, y_std_1s, extra_smooth_seconds


def lat_smoothing_for_output(model_output: dict[str, np.ndarray], base_lat_smooth_seconds: float,
                             internal_output: bool) -> tuple[float, float, float]:
  """(smooth seconds, y_std_1s, extra) for this output's lateral action.

  An internal (comma GPU) model with its own action head (RDF, CH Driving, Polaris Vega/Vega 2) gets no smoothing:
  upstream (commaai 875a6b7e, CH Driving's branch) and StarPilot (where Polaris comes from) use that head's lateral
  acceleration unsmoothed (LAT_SMOOTH_SECONDS = 0.0) and feed it the bare steering delay as action_t (ModelState's
  internal_action_t). In 0000024f/00000250 (2026-11-24) these models' action asked for 77-83 % of the curvature driven
  in 15-45 km/h turns while the same model's plan asked for 90-97 %. The stock model and other plan-only models keep
  LatSmoothSec; Jetson/eGPU outputs keep their current handling."""
  if internal_output and 'action' in model_output:
    return 0.0, 0.0, 0.0
  return get_lat_smooth_seconds_dynamic(model_output, base_lat_smooth_seconds)


def get_action_from_model(model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                          lat_action_t: float, long_action_t: float, v_ego: float, lat_smooth_seconds: float, vEgoStopping: float,
                          min_speed: float = ACTION_MIN_SPEED) -> log.ModelDataV2.Action:
  plan = model_output['plan'][0]
  desired_accel, should_stop, _, desired_velocity_now = get_accel_from_plan(plan[:,Plan.VELOCITY][:,0],
                                                   plan[:,Plan.ACCELERATION][:,0],
                                                   ModelConstants.T_IDXS,
                                                   action_t=long_action_t,
                                                   vEgoStopping=vEgoStopping)
  plan_curvature = get_curvature_from_plan(plan[:,Plan.T_FROM_CURRENT_EULER][:,2],
                                           plan[:,Plan.ORIENTATION_RATE][:,2],
                                           ModelConstants.T_IDXS,
                                           v_ego,
                                           lat_action_t)
  if 'action' not in model_output:
    desired_curvature = plan_curvature
  else:
    desired_accel = model_output['action'][0,1]
    action_curvature = model_output['action'][0,0] / (max(min_speed, v_ego))**2
    # 출발 극저속(0~9 km/h)에서는 action 헤드의 미세 영점 편차가 저속 토크 게인과 결합해 좌우 출렁임을 유발하므로
    # 영점 편차가 없는 기하학적 경로 곡률(plan_curvature)에서 action 곡률로 속도 비율에 따라 매끄럽게 전환한다.
    if min_speed > ACTION_PLAN_BLEND_START_SPEED and v_ego < min_speed:
      action_weight = float(np.interp(v_ego, [ACTION_PLAN_BLEND_START_SPEED, min_speed], [0.0, 1.0]))
      desired_curvature = (1.0 - action_weight) * plan_curvature + action_weight * action_curvature
    else:
      desired_curvature = action_curvature
  desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, LONG_SMOOTH_SECONDS)
  desired_velocity_now = smooth_value(desired_velocity_now, prev_action.desiredVelocity, LONG_SMOOTH_SECONDS)

  if v_ego > MIN_LAT_CONTROL_SPEED:
    desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, lat_smooth_seconds)
  else:
    desired_curvature = prev_action.desiredCurvature

  return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature),
                                desiredAcceleration=float(desired_accel),
                                shouldStop=bool(should_stop),
                                desiredVelocity=float(desired_velocity_now))

class ModelState:
  prev_desire: np.ndarray  # for tracking the rising edge of the pulse

  def __init__(self, cam_w: int, cam_h: int, usbgpu: bool, pkl_path=None, *, enable_shadow=True, check_finite=False):
    input_devices = get_tg_input_devices(PROCESS_NAME, usbgpu)
    self.WARP_DEV, self.QUEUE_DEV = input_devices['WARP_DEV'], input_devices['QUEUE_DEV']
    jits = load_oob(open_file_chunked(pkl_path or modeld_pkl_path(usbgpu)))
    metadata = jits['metadata']
    self.input_shapes = metadata['input_shapes']
    # a selected model may keep its history queues inside the ONNX (compile_modeld_state.py)
    self.state_model = compile_modeld_state.is_state_model(self.input_shapes)
    # camera roles: buffers and transforms are passed per camera, whatever the model names its image inputs
    self.vision_input_names = ['img', 'big_img'] if self.state_model else [k for k in self.input_shapes if 'img' in k]
    self.output_slices = metadata['output_slices']
    # an internal model with its own action head takes the bare steering delay as action_t (lat_smoothing_for_output);
    # the eGPU copy of this class and plan-only models keep the delay that includes LatSmoothSec
    self.bare_action_t = not usbgpu and 'action' in self.output_slices

    self.prev_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    self.usbgpu = usbgpu
    # a user-selected internal model is not the stock artifact; reject non-finite outputs like the eGPU path
    self.check_finite = usbgpu or check_finite

    self.frame_skip = ModelConstants.MODEL_RUN_FREQ // ModelConstants.MODEL_CONTEXT_FREQ
    if self.state_model:
      state_dtypes = {k: np.dtype(v) for k, v in jits['state_dtypes'].items()}
      self.input_queues, self.npy = compile_modeld_state.make_state_input_queues(self.input_shapes, state_dtypes, device=self.QUEUE_DEV)
      self.policy_inputs = compile_modeld_state.policy_inputs(self.input_shapes)
    else:
      self.input_queues, self.npy = make_input_queues(self.input_shapes, self.frame_skip, device=self.QUEUE_DEV)
      self.policy_inputs = POLICY_INPUTS
    self.full_frames: dict[str, Tensor] = {}
    self._blob_cache: dict[int, Tensor] = {}
    self.parser = Parser()
    self.frame_buf_params = {k: get_nv12_info(cam_w, cam_h) for k in ('img', 'big_img')}
    self.run_policy = jits['run_policy']
    self.warp = jits[(cam_w,cam_h)]
    self.signal_shadow = ShadowClient.optional(modeld_pkl_path(False).parent / 'driving_supercombo.onnx') if enable_shadow and not usbgpu else None

  def slice_outputs(self, model_outputs: np.ndarray, output_slices: dict[str, slice]) -> dict[str, np.ndarray]:
    parsed_model_outputs = {k: model_outputs[np.newaxis, v] for k,v in output_slices.items()}
    return parsed_model_outputs

  @property
  def history_steps(self) -> int:
    """How many 20 Hz runs the recurrent history takes to fill after a reset."""
    return int(self.input_shapes['state_feat_q'][0] if self.state_model else self.input_shapes['features_buffer'][1] * self.frame_skip)

  @property
  def desire_history(self) -> str:
    return 'state_desire_q' if self.state_model else 'desire_q'

  def clear_desire_history(self) -> bool:
    """Zero the desire pulses the model still sees (the last 5 to 7 s of them), so its next run plans as if no lane change
    had been asked for: LaneChangeBsmAbort. A state model hands its own back with every run; between two runs they are here."""
    q = self.input_queues.get(self.desire_history)
    if q is None:
      return False
    q._buffer().copyin(memoryview(bytearray(q.numel() * q.dtype.itemsize)))
    return True

  def reset(self):
    # Returning from a recovered external model must not reuse old local history.
    self.prev_desire[:] = 0
    for array in self.npy.values():
      array[:] = 0
    for name, tensor in self.input_queues.items():
      if name.endswith('_q'):
        tensor._buffer().copyin(memoryview(bytearray(tensor.numel() * tensor.dtype.itemsize)))

  def run(self, bufs: dict[str, VisionBuf], transforms: dict[str, np.ndarray],
          inputs: dict[str, np.ndarray], prepare_only: bool) -> dict[str, np.ndarray] | None:
    for key in bufs.keys():
      stride, y_height, uv_height, yuv_size = self.frame_buf_params[key]
      frame_data = np.frombuffer(bufs[key].data, dtype=np.uint8)
      if self.WARP_DEV.split(':', 1)[0] in ('CUDA', 'NV'):
        # VisionIPC buffers are host memory on discrete GPUs. from_blob would
        # incorrectly treat their address as a GPU pointer and fault.
        uv_offset = stride * y_height
        if len(frame_data) != yuv_size or bufs[key].stride != stride or bufs[key].uv_offset != uv_offset:
          # PC camera sources may provide tightly packed NV12. Convert them to
          # the Venus layout expected by the compiled model warp.
          src_stride = bufs[key].stride
          src_uv_offset = bufs[key].uv_offset
          packed_frame = np.zeros(yuv_size, dtype=np.uint8)
          src_y_height = min(bufs[key].height, src_uv_offset // src_stride)
          src_uv_height = min(bufs[key].height // 2, max(0, len(frame_data) - src_uv_offset) // src_stride)
          copy_width = min(bufs[key].width, src_stride, stride)
          src_y = frame_data[:src_stride * src_y_height].reshape(src_y_height, src_stride)
          src_uv = frame_data[src_uv_offset:src_uv_offset + src_stride * src_uv_height].reshape(src_uv_height, src_stride)
          dst_y = packed_frame[:uv_offset].reshape(y_height, stride)
          dst_uv = packed_frame[uv_offset:uv_offset + stride * uv_height].reshape(uv_height, stride)
          dst_y[:src_y_height, :copy_width] = src_y[:, :copy_width]
          dst_uv[:src_uv_height, :copy_width] = src_uv[:, :copy_width]
          frame_data = packed_frame
        self.full_frames[key] = Tensor(frame_data, device=self.WARP_DEV).realize()
      else:
        ptr = frame_data.ctypes.data
        # Integrated GPUs can access the VisionIPC ringbuffer directly.
        cache_key = (key, ptr)
        if cache_key not in self._blob_cache:
          self._blob_cache[cache_key] = Tensor.from_blob(ptr, (yuv_size,), dtype='uint8', device=self.WARP_DEV)
        self.full_frames[key] = self._blob_cache[cache_key]

    # Model decides when action is completed, so desire input is just a pulse triggered on rising edge
    inputs['desire_pulse'][0] = 0
    self.npy['desire'][:] = np.where(inputs['desire_pulse'] - self.prev_desire > .99, inputs['desire_pulse'], 0)
    self.prev_desire[:] = inputs['desire_pulse']
    self.npy['traffic_convention'][:] = inputs['traffic_convention']
    self.npy['action_t'][:] = inputs['internal_action_t'] if self.bare_action_t and 'internal_action_t' in inputs else inputs['action_t']
    self.npy['tfm'][:,:] = transforms['img'][:,:]
    self.npy['big_tfm'][:,:] = transforms['big_img'][:,:]

    warped = self.warp(**{k: self.input_queues[k] for k in WARP_INPUTS}, frame=self.full_frames['img'], big_frame=self.full_frames['big_img'])

    if prepare_only:
      return None

    outs, = self.run_policy(
      **{k: self.input_queues[k] for k in self.policy_inputs if k in self.input_queues}, warped=warped
    )
    model_output = outs.numpy()[0]
    shadow_payload = self.signal_shadow.capture(model_output, self.npy) if self.signal_shadow is not None else None
    if self.check_finite and not np.all(np.isfinite(model_output)):
      raise RuntimeError("eGPU model output is not finite" if self.usbgpu else "selected internal model output is not finite")
    outputs_dict = self.parser.parse_outputs(self.slice_outputs(model_output, self.output_slices))
    if not self.state_model:  # a state model feeds its hidden state back inside the ONNX
      self.npy['prev_feat'][:] = model_output[self.output_slices['hidden_state']]

    if SEND_RAW_PRED:
      outputs_dict['raw_pred'] = model_output.copy()
    if shadow_payload is not None:
      outputs_dict['_signal_shadow'] = shadow_payload
    return outputs_dict


def desire_history_clearable(model, usbgpu_model_loaded: bool) -> bool:
  """Whether LaneChangeBsmAbort may turn a lane change back now: the desire history of the model that drives can be cleared.
  From the next run on the model then plans what it would have planned without the lane change, back to the lane the car
  centre is in: to the last bit in open-loop replays of 5 Traverse lane changes with the stock model and the 6 others for the
  comma's GPU, and of 2 of them with Springbok (2026-12-30). A Jetson's engine has to be built for it, and says whether it
  is (jetlink/orin.can_forget). Not for an eGPU model: nobody has checked one."""
  if usbgpu_model_loaded:
    return False
  if getattr(model, 'active', False):  # the Jetson drives
    return getattr(model, 'desire_clearable', False) is True
  target = getattr(model, 'small', model)
  return isinstance(target, ModelState) and target.desire_history in target.input_queues


def clear_model_desire_history(model) -> bool:
  target = model if getattr(model, 'active', False) else getattr(model, 'small', model)
  return bool(getattr(target, 'clear_desire_history', lambda: False)())


def create_internal_model(cam_w: int, cam_h: int, usbgpu_model_loaded: bool, model_state=None, requested=None):
  """The internal (comma GPU) model and the user selection it runs (None for the stock model).

  A model selected in carrot web replaces the stock one only when its artifact matches this build and camera; any
  problem keeps the stock model. Its outputs differ from the stock ONNX the signal shadow compares against, so the
  shadow stays off for it.
  """
  model_state = model_state or ModelState
  selected = internal_model.select_for_modeld(cam_w, cam_h, requested=requested)
  if selected is not None:
    try:
      model = model_state(cam_w, cam_h, False, pkl_path=selected.pkl_path, enable_shadow=False, check_finite=True)
      internal_model.mark_loaded(selected)
      cloudlog.warning("internal model selected: %s %s", selected.model.id, selected.model.sha256)
      return model, selected
    except Exception:
      cloudlog.exception("selected internal model %s failed to load; using the stock model", selected.model.id)
      internal_model.record_load_failure(selected)
  return model_state(cam_w, cam_h, False, enable_shadow=not usbgpu_model_loaded), None


def install_clean_stop_handler() -> None:
  """The manager stops modeld with SIGINT. Mark that stop as clean, also while the selected model is still loading,
  so only a crash (no mark) counts against it; then raise KeyboardInterrupt as the default handler does."""
  def stop_cleanly(signum, frame):
    internal_model.mark_clean_stop()
    signal.default_int_handler(signum, frame)
  signal.signal(signal.SIGINT, stop_cleanly)


class LiveSwitch:
  """Switch the internal model selected in the carrot web while driving, between frames, when the selection is ready
  to load (stock, or compiled for this build and camera: compiling needs the parked manager).

  The switch stalls modeld while it loads and the new model starts with an empty history, so nothing may control the
  car from the request until that history has filled:
    IDLE -> REQUESTED: InternalModelSwitching is set. selfdrived then raises internalModelSwitching (no entry only;
      not selfdriveInitializing, which also stops card's control messages) and controlsd keeps AlwaysLateral off.
    REQUESTED -> loading: only once onroadEvents and selfdriveState published after the request show that event with
      nothing engaged, and carControl published after controlsd re-read the flag shows no lateral or longitudinal
      control. From then on nothing can engage. Engaged meanwhile, or no confirmation in time: the request is
      withdrawn and retried later.
    WARMING -> IDLE: the flag is cleared after the new model itself produced a full history of outputs.
  Only while the internal model alone produces the outputs (no eGPU model, no Jetlink client), and Jetlink may not join
  from the request until the end, so the outputs counted are the new model's. A selection changed while waiting for the
  confirmation withdraws the request. Every flag write is a blocking put, so a late clear never lands after a newer
  set.
  The Jetson's model changes on the same terms when the driver chose another one (jetson: the Jetlink wrapper while that
  goes on). There is nothing to load here then: the present one is let go of, and nothing may control the car for as many
  outputs as the internal model needs for its history. The chosen one may join meanwhile, and drives for two seconds
  before the block ends: by then nothing is left of what the internal one said with half a history."""
  CHECK_FRAMES = 20  # once a second
  ACK_TIMEOUT_S = 3.0
  CONTROLSD_REREAD_S = 0.2  # controlsd reads the flag every frame (100 Hz)
  MAX_AGE_S = 0.3  # selfdriveState and carControl (100 Hz) used as the confirmation must be this fresh
  EVENTS_MAX_AGE_S = 1.5  # onroadEvents is published on change and once a second
  EXTRA_STEPS = 20  # one more second of outputs on top of the history
  JOINED_STEPS = 40  # outputs of the Jetson's model behind the block
  RETRY_AFTER_TIMEOUT_S = 10.0  # an unconfirmed block is not requested again right away (it keeps AlwaysLateral off)
  IDLE, REQUESTED, WARMING = "idle", "requested", "warming"
  BLOCK_EVENT = log.OnroadEvent.EventName.internalModelSwitching

  def __init__(self, params, internal_selected, token: int, history_steps: int = 0):
    self.params = params
    self.token = token  # the request the running model was loaded for, read before loading it
    self.running_sha = internal_selected.model.sha256 if internal_selected is not None else internal_model.stock_model().sha256
    self.phase = self.IDLE
    self.requested_at_ns = 0
    self.pending_token = token
    self.steps = self.steps_needed = 0
    self.retry_at_ns = 0
    self.idle_at = None  # REQUESTED: the first selfdriveState that shows nothing engaged while it refuses to
    self.jetson = None
    self.jetson_drove = False  # WARMING: the last output was the Jetson's
    if history_steps and params.get_bool("InternalModelSwitching"):
      # Set at this start: modeld stopped during a switch (the flag is cleared at ignition on and on and offroad, so
      # a normal start never sees it). The block stays until the model loaded now has a full history of its own.
      self.phase, self.steps_needed = self.WARMING, history_steps + self.EXTRA_STEPS
      cloudlog.warning("internal model switch interrupted by a modeld restart; blocking until %d outputs", self.steps_needed)
    else:
      self._block(False)

  def _block(self, value: bool) -> None:
    self.params.put_bool("InternalModelSwitching", value)

  def wanted(self, frame: int, engaged: bool, cam_w: int, cam_h: int, internal_only: bool = True) -> bool:
    """IDLE: a new, ready selection of another model while nothing is engaged and the internal model alone drives,
    with InternalModelLiveSwitch on (off by default: the selection then waits for the next start, as before)."""
    if (self.phase != self.IDLE or frame % self.CHECK_FRAMES or engaged or not internal_only or
        time.monotonic_ns() < self.retry_at_ns or not self.params.get_bool("InternalModelLiveSwitch")):
      return False
    token = internal_model.request_token()
    if token == self.token or not internal_model.live_switch_ready(cam_w, cam_h):
      return False  # an uncompiled selection keeps being checked; the manager compiles it once parked
    if internal_model.requested_model().sha256 == self.running_sha:
      self.token = token  # the running model was selected again
      return False
    self.pending_token = token
    return True

  def wanted_on_jetson(self, frame: int, engaged: bool, model) -> bool:
    """IDLE: the Jetson's model drives, nothing is engaged, and the driver chose another one."""
    if (self.phase != self.IDLE or frame % self.CHECK_FRAMES or engaged or time.monotonic_ns() < self.retry_at_ns or
        not hasattr(model, 'chosen')):
      return False
    token = model.chosen()
    if token is None:
      return False
    self.pending_token, self.jetson = token, model
    return True

  def leave_jetson(self, history_steps: int) -> None:
    """REQUESTED and confirmed: from the next output on the internal model drives."""
    self.jetson.leave()
    self.phase, self.steps, self.steps_needed, self.jetson_drove = self.WARMING, 0, history_steps + self.EXTRA_STEPS, False

  def request(self) -> None:
    self._block(True)
    self.phase, self.requested_at_ns, self.idle_at = self.REQUESTED, time.monotonic_ns(), None

  def withdraw(self, timed_out: bool = False) -> None:
    """The selection stays pending: it is requested again once nothing is engaged (after a pause if unconfirmed)."""
    self._block(False)
    self.phase, self.jetson = self.IDLE, None
    if timed_out:
      self.retry_at_ns = time.monotonic_ns() + int(self.RETRY_AFTER_TIMEOUT_S * 1e9)

  def acknowledged(self, sm, engaged: bool) -> str:
    """REQUESTED: 'go' once the block is confirmed; 'engaged', 'changed', 'off' (InternalModelLiveSwitch turned off
    before the load) or 'timeout' withdraw it; else 'wait'.

    Confirmed: onroadEvents carries the block event and was published after the request; a selfdriveState published
    after that shows nothing engaged; a carControl published after that state, and after controlsd re-read the flag,
    shows no lateral or longitudinal control; the state and control messages are valid and fresh. From that state on
    selfdrived refuses to engage and controlsd keeps AlwaysLateral off. It is remembered: the cameras may always see a
    newer state than the control that answers it."""
    now = time.monotonic_ns()
    if engaged:
      return "engaged"
    if self.jetson is not None:
      if self.jetson.chosen() != self.pending_token:
        return "changed"  # also when its Jetson is gone
    elif not self.params.get_bool("InternalModelLiveSwitch"):
      return "off"  # nothing loaded yet: the selection waits for the next start, as with the setting off
    elif internal_model.request_token() != self.pending_token:
      return "changed"  # its readiness was checked for the earlier selection
    if now - self.requested_at_ns > self.ACK_TIMEOUT_S * 1e9:
      return "timeout"
    events_at, state_at, control_at = sm.logMonoTime['onroadEvents'], sm.logMonoTime['selfdriveState'], sm.logMonoTime['carControl']
    fresh = (all(sm.valid[s] and sm.alive[s] and now - sm.logMonoTime[s] <= self.MAX_AGE_S * 1e9 for s in ('selfdriveState', 'carControl'))
             and now - events_at <= self.EVENTS_MAX_AGE_S * 1e9)
    blocked = events_at > self.requested_at_ns and any(e.name == self.BLOCK_EVENT for e in sm['onroadEvents'])
    idle_state = not (sm['selfdriveState'].enabled or sm['selfdriveState'].active)
    if self.idle_at is None and fresh and blocked and idle_state and state_at > events_at:
      self.idle_at = state_at
    idle_control = (self.idle_at is not None and control_at > max(self.idle_at, self.requested_at_ns + self.CONTROLSD_REREAD_S * 1e9) and
                    not (sm['carControl'].latActive or sm['carControl'].longActive or sm['carControl'].enabled))
    return "go" if fresh and blocked and idle_state and idle_control else "wait"

  def switch(self, model, small_model, cam_w: int, cam_h: int, usbgpu_model_loaded: bool, bufs):
    """Load the selection in place of small_model. Returns (model, small_model, selected), the caller dropping the old
    one, or None when the selection changed since the confirmation."""
    from openpilot.selfdrive.modeld.internal_model_warmup import warm_internal_model
    started = time.monotonic()
    request = internal_model.read_json(internal_model.request_path())  # one snapshot: token and model together
    try:
      token = int(request.get("token") or 0)
    except (TypeError, ValueError):
      token = 0
    if token != self.pending_token or not self.params.get_bool("InternalModelLiveSwitch"):
      # changed after the confirmation (the caller withdraws and the new selection is checked from the start), or the
      # setting was turned off: nothing is loaded. Once loading starts, turning it off keeps the block until the new
      # model's history is full (WARMING).
      return None
    requested = internal_model.find(request.get("id")) or internal_model.stock_model()
    if not requested.stock:
      install_clean_stop_handler()  # as at startup; the stock model keeps the default SIGINT behaviour
    new_small, selected = create_internal_model(cam_w, cam_h, usbgpu_model_loaded, requested=requested)
    failed = None
    try:
      if selected is not None:
        internal_model.mark_loading(selected)  # a native crash in the warmup counts against it, as at startup
      warm_internal_model(new_small, {name: bufs[name] for name in new_small.vision_input_names})
      if selected is not None:
        internal_model.mark_loaded(selected)
    except Exception:
      if selected is None:
        raise
      cloudlog.exception("internal model %s failed its warmup after a live switch; using the stock model", selected.model.id)
      internal_model.record_runtime_failure(selected)
      failed = selected
    if failed is not None:
      # outside the except block, so its traceback no longer holds the failed model; the stock model explicitly, not
      # whatever the carrot web selects by now
      new_small = selected = None
      new_small = ModelState(cam_w, cam_h, False, enable_shadow=not usbgpu_model_loaded)
      warm_internal_model(new_small, {name: bufs[name] for name in new_small.vision_input_names})
    if model is small_model:
      model = new_small
    elif getattr(model, 'small', None) is small_model:
      model.small = new_small  # the Jetlink wrapper runs or keeps it on standby
    self.token = token  # the request the loaded model came from (the selection may have changed since the request)
    self.running_sha = selected.model.sha256 if selected is not None else internal_model.stock_model().sha256
    self.phase, self.steps, self.steps_needed = self.WARMING, 0, new_small.history_steps + self.EXTRA_STEPS
    cloudlog.warning("internal model switched live to %s in %.2fs", selected.model.id if selected else internal_model.STOCK_ID,
                     time.monotonic() - started)
    return model, new_small, selected

  def produced(self, internal_produced: bool, output: bool) -> None:
    """WARMING: count the new model's own outputs (internal_produced: decided after the run); clear the block once its
    history is full."""
    if self.phase != self.WARMING:
      return
    if output and self.jetson is not None and internal_produced == self.jetson_drove:
      self.jetson_drove = not internal_produced
      self.steps = min(self.steps, self.steps_needed - self.JOINED_STEPS) if self.jetson_drove else 0  # lost: it begins again
    if output and (internal_produced or self.jetson is not None):
      self.steps += 1
    if self.steps >= self.steps_needed:
      self._block(False)
      self.phase, self.jetson = self.IDLE, None

  def hold_jetlink(self, model) -> None:
    """While the internal model changes, Jetlink may not join: the outputs counted must be the new one's."""
    if self.phase != self.IDLE and self.jetson is None and hasattr(model, 'join_allowed'):
      model.join_allowed = False


def main(demo=False):
  cloudlog.warning("modeld init")

  params = Params()
  usbgpu_pkl_path = usbgpu_compiled_path()
  _compiled = usbgpu_pkl_path is not None
  _hardware_seen = params.get_bool("UsbGpuHardwareSeen")
  _present = usbgpu_present()
  if not _present and _compiled and _hardware_seen:
    cloudlog.warning(
      f"eGPU USB not present at modeld start; waiting up to {USBGPU_DISCOVERY_GRACE_SECONDS:.1f}s for SuperSpeed enumeration"
    )
    _present = wait_for_usbgpu_present(USBGPU_DISCOVERY_GRACE_SECONDS, USBGPU_DISCOVERY_POLL_INTERVAL)
    if _present:
      cloudlog.warning("eGPU USB enumerated during startup grace period")
    else:
      cloudlog.warning("eGPU USB still absent after startup grace period; using internal model")
  _startup_failed = params.get_bool("UsbGpuStartupFailed")
  USBGPU = _present and _compiled and not _startup_failed
  cloudlog.warning(f"usbgpu present: {_present}, compiled: {_compiled}, startup_failed: {_startup_failed}, requested: {USBGPU}")
  params.put_bool("UsbGpuPresent", _present)
  if _present or _compiled:
    params.put_bool("UsbGpuHardwareSeen", True)
  params.put_bool("UsbGpuCompiled", _compiled)
  params.put_bool("UsbGpuLoading", USBGPU)
  params.put_bool("UsbGpuActive", False)
  if _present and (not _compiled or _startup_failed):
    queue_usbgpu_error_tmux(params, "USB present but eGPU model unavailable at startup")
  use_wide_camera = bool(params.get("UseWideCamera", return_default=True))

  config_realtime_process(7, 54)

  # visionipc clients
  while True:
    available_streams = VisionIpcClient.available_streams("camerad", block=False)
    vipc_client_main_stream, use_extra_client = select_vision_streams(
      available_streams,
      VisionStreamType.VISION_STREAM_ROAD,
      VisionStreamType.VISION_STREAM_WIDE_ROAD,
      use_wide_camera,
    )
    if vipc_client_main_stream is not None:
      break
    time.sleep(.1)

  main_wide_camera = vipc_client_main_stream == VisionStreamType.VISION_STREAM_WIDE_ROAD
  vipc_client_main = VisionIpcClient("camerad", vipc_client_main_stream, True)
  vipc_client_extra = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, False)
  cloudlog.warning(f"vision stream set up, use_wide_camera: {use_wide_camera}, main_wide_camera: {main_wide_camera}, use_extra_client: {use_extra_client}")

  while not vipc_client_main.connect(False):
    time.sleep(0.1)
  while use_extra_client and not vipc_client_extra.connect(False):
    time.sleep(0.1)

  cloudlog.warning(f"connected main cam with buffer size: {vipc_client_main.buffer_len} ({vipc_client_main.width} x {vipc_client_main.height})")
  if use_extra_client:
    cloudlog.warning(f"connected extra cam with buffer size: {vipc_client_extra.buffer_len} ({vipc_client_extra.width} x {vipc_client_extra.height})")

  st = time.monotonic()
  cloudlog.warning("loading model")
  model = None
  usbgpu_model_loaded = False
  if USBGPU:
    usbgpu_model = None
    precompiled = usbgpu_pkl_path.name == 'model.pkl' and (usbgpu_pkl_path.parent / 'installed.json').is_file()
    # Repeatedly reloading the same large PKL cannot repair a persistently down
    # PCIe link. One retry allows delayed readiness, then start the internal model.
    init_attempts = USBGPU_PRECOMPILED_INIT_ATTEMPTS if precompiled else USBGPU_INIT_ATTEMPTS

    def load_usbgpu_model():
      nonlocal usbgpu_model
      for attempt in range(1, init_attempts + 1):
        try:
          if precompiled:
            from openpilot.selfdrive.modeld.precompiled_runner import PrecompiledModelState
            usbgpu_model = PrecompiledModelState(vipc_client_main.width, vipc_client_main.height, usbgpu_pkl_path)
          else:
            usbgpu_model = ModelState(vipc_client_main.width, vipc_client_main.height, True, usbgpu_pkl_path)
          return
        except Exception as exc:
          if usbgpu_pcie_not_ready(exc) and attempt < init_attempts:
            cloudlog.warning(f"eGPU PCIe link not ready; retrying ({attempt}/{init_attempts}): {exc!r}")
            time.sleep(USBGPU_INIT_RETRY_INTERVAL)
            refresh_usbgpu_device_cache()
            continue
          cloudlog.exception("eGPU model load failed")
          queue_usbgpu_error_tmux(params, "model load failed")
          return

    loader = threading.Thread(target=load_usbgpu_model, name="usbgpu-model-loader", daemon=True)
    loader.start()
    loader.join(USBGPU_MODEL_LOAD_TIMEOUT)
    if loader.is_alive():
      cloudlog.error(f"eGPU model load timed out after {USBGPU_MODEL_LOAD_TIMEOUT}s")
      queue_usbgpu_error_tmux(params, "model load timed out")
      params.put_bool("UsbGpuStartupFailed", True)
      params.put_bool("UsbGpuLoading", False)
      # A Python thread cannot be stopped safely. Terminate modeld so the
      # process restart releases every tinygrad/libusb resource, then use the
      # internal model for the rest of this ignition cycle.
      raise RuntimeError("eGPU model loader did not terminate")
    model = usbgpu_model
    if model is None:
      params.put_bool("UsbGpuStartupFailed", True)
    usbgpu_model_loaded = model is not None
    params.put_bool("UsbGpuActive", usbgpu_model_loaded)

  # Keep the internal-GPU model ready so a USB disconnect or runtime error does
  # not take modeld down while driving.
  phase_start = time.monotonic()
  # A standby model must not spawn a separate experimental ONNX observer that
  # receives no live samples. Keep standby inference/warmup and fallback intact;
  # optional comparison remains available when internal inference starts active.
  if not internal_model.requested_model().stock:
    install_clean_stop_handler()
  start_token = internal_model.request_token()  # before loading: a selection made while it loads is still switched to
  small_model, internal_selected = create_internal_model(vipc_client_main.width, vipc_client_main.height,
                                                         usbgpu_model_loaded) if model is None or USBGPU else (None, None)
  internal_health = internal_model.HealthTracker(internal_selected)
  live_switch = LiveSwitch(params, internal_selected, start_token, getattr(small_model, 'history_steps', 0))
  if usbgpu_model_loaded:
    from openpilot.selfdrive.modeld.internal_model_warmup import warm_internal_model_from_camera
    try:
      if internal_selected is not None:
        internal_model.mark_loading(internal_selected)
      warm_internal_model_from_camera(small_model, vipc_client_main)
      if internal_selected is not None:
        internal_model.mark_loaded(internal_selected)
    except Exception:
      if internal_selected is not None:  # the restart then uses the stock model
        internal_model.record_runtime_failure(internal_selected)
      raise
  cloudlog.warning("model startup internal model: %.3fs, loaded=%s", time.monotonic() - phase_start, small_model is not None)
  if model is None:
    model = small_model
  # Keep the existing eGPU selection unchanged. A separate USB owner handles
  # external computers and late server startup through the selected Jetlink model.
  if not USBGPU and os.path.isfile('/AGNOS'):
    phase_start = time.monotonic()
    adapter_ready = False
    try:
      from openpilot.selfdrive.modeld.jetlink.model import JoiningModel
      model = JoiningModel(model, vipc_client_main.width, vipc_client_main.height)
      adapter_ready = True
    except Exception:
      cloudlog.exception('Jetlink camera adapter unavailable; retaining internal model')
    if adapter_ready and use_extra_client and not main_wide_camera:
      try:
        from openpilot.selfdrive.modeld.parallax.drive import ParallaxDrive
        model.parallax = ParallaxDrive()
      except Exception:
        cloudlog.exception('Parallax unavailable')
    cloudlog.warning("model startup Jetlink wrapper: %.3fs, created=%s", time.monotonic() - phase_start, adapter_ready)
  # Loading is not complete until the first model result is published. The
  # first eGPU execution can spend several seconds initializing queues/kernels
  # after the PKL has loaded; clearing this here causes a false commIssue while
  # modelV2 and its downstream services are still waiting for their first data.
  usbgpu_startup_pending = usbgpu_model_loaded
  egpu_recovery = None
  internal_needs_reset = False
  if usbgpu_model_loaded and precompiled:
    from openpilot.selfdrive.modeld.egpu_recovery import EgpuRecovery
    try:
      egpu_recovery = EgpuRecovery(usbgpu_pkl_path, vipc_client_main.width, vipc_client_main.height)
    except Exception:
      cloudlog.exception('eGPU background recovery unavailable')
  if not usbgpu_startup_pending:
    params.put_bool("UsbGpuLoading", False)
  cloudlog.warning(f"models loaded in {time.monotonic() - st:.1f}s, modeld starting")

  # messaging
  pm = PubMaster(["modelV2", "drivingModelData", "cameraOdometry"])
  from openpilot.selfdrive.modeld.hipass_guide import HiPassGuide
  from openpilot.selfdrive.modeld.turn_guide import TurnGuide
  from openpilot.selfdrive.car.stock_lane_markings import lane_boottime_ns
  sm = SubMaster(["deviceState", "carState", "roadCameraState", "liveCalibration", "driverMonitoringState", "carControl", "selfdriveState", "livePose", "liveDelay", "carrotMan", "radarState",
                  "onroadEvents", "roadMarks", "controlsState"])

  publish_state = PublishState()
  from openpilot.selfdrive.navigation.map_client import MapInput
  map_input = MapInput()
  params = Params()

  # setup filter to track dropped frames
  frame_dropped_filter = FirstOrderFilter(0., 10., 1. / ModelConstants.MODEL_RUN_FREQ)
  frame_id = 0
  last_vipc_frame_id = 0
  run_count = 0

  model_transform_main = np.zeros((3, 3), dtype=np.float32)
  model_transform_extra = np.zeros((3, 3), dtype=np.float32)
  calib_done = False
  live_calib_seen = False
  device_from_calib_euler = dc = None
  calib_pending = False  # a liveCalibration update received while no camera pair arrived (live switch withdraw path)
  buf_main, buf_extra = None, None
  meta_main = FrameMeta()
  meta_extra = FrameMeta()


  if demo:
    CP = get_demo_car_params()
  else:
    CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("modeld got CarParams: %s", CP.brand)
  hipass = HiPassGuide(CP.minSteerSpeed) if use_extra_client else None
  turn_guide = TurnGuide(CP.minSteerSpeed) if use_extra_client else None

  # TODO this needs more thought, use .2s extra for now to estimate other delays
  # TODO Move smooth seconds to action function
  lat_delay = CP.steerActuatorDelay + .2 + LAT_SMOOTH_SECONDS
  long_delay = CP.longitudinalActuatorDelay + LONG_SMOOTH_SECONDS
  # Bolt ACC with pedal keeps StarPilot's CarParams delay above instead of the LongActuatorDelay Param below
  fixed_long_delay = bolt_acc_pedal_long_actuator_delay(CP) is not None
  prev_action = log.ModelDataV2.Action()

  DH = DesireHelper(
    has_rear_bsm=has_hyundai_auto_overtake_support(CP),
    boundary_indicator_supported=(CP.brand == 'hyundai' and not CP.passive),
  )
  DH.pass_nudge = PassNudge.for_car(CP, sm, params)
  lane_move = ModelLaneMove()
  DH.right_ahead.sensors = CP.enableBsm and not CP.radarUnavailable

  frame = 0
  custom_lat_delay = 0.0
  lat_smooth_seconds = LAT_SMOOTH_SECONDS
  vEgoStopping = get_stopping_speed(params)
  camera_yaw_trim_deg = params.get_float("CameraYawTrimDeg") * 0.01
  calib_done = False
  lat_delay_dynamic = lat_smooth_seconds
  lat_delay_base = 0.0  # the steering delay alone (SteerActuatorDelay, or the learned delay when that is 0)
  diagnostics = RuntimeDiagnostics('modeld', cloudlog.event)
  # Settings, and what is on the USB hub, are read by threads of ordinary priority: a frame does not wait for them.
  io = ControlIO()
  DH.params = Tuning(io, DH.params, interval=1., raw=('LaneChangeMinSpeed',), floats=('LaneChangeDelay',),
                     ints=('LaneChangeNeedTorque', 'LaneChangeBsd', 'LaneLineCheck', 'BlinkerLatchedTurn', 'AutoTurnControl',
                           'AutoTurnControlRightLaneChange', 'AutoBlinkerControl',
                           'AutoOvertakeMinSpeed', 'AutoOvertakeSpeedDropPct', 'AutoOvertakeMaxDropPct',
                           'AutoOvertakeFastSpeedDiff', 'AutoOvertakeSlowTime', 'AutoOvertakeCooldown'),
                     bools=('LaneChangeLeverWait', 'LaneChangeBsmAbort', 'ObdControl', 'ObdTurnSignalHold',
                            'ManualLaneChangeIndicator', 'ManualTurnIndicator', 'ModelDesireIndicator', 'ModelPathIndicator',
                            'AutoOvertakeEnabled', 'AutoOvertakeReturnEnabled', 'VNaviJunctionAssist', 'CenterlineReturnGuard'))
  params = Tuning(io, params, interval=1., floats=('SteerActuatorDelay', 'LatSmoothSec', 'LongActuatorDelay', 'CameraYawTrimDeg'),
                  ints=('WideTurnGuide', 'HiPassGuide'),
                  live_floats=('VEgoStopping',))   # get_stopping_speed() writes it back when it is out of range
  io.start()
  status_poll = DeviceStatus(Params, usbgpu_present, usbgpu_compiled_path)
  while True:
    loop_start, cpu_start = time.monotonic(), time.thread_time()
    frame += 1
    if frame == 1 or frame % 20 == 0:
      try:
        if turn_guide is not None:
          turn_guide.select(params.get_int("WideTurnGuide"))
        if hipass is not None:
          hipass.select(params.get_int("HiPassGuide"))
      except Exception:
        pass
    if frame % 100 == 0:
      custom_lat_delay = params.get_float("SteerActuatorDelay") * 0.01
      lat_smooth_seconds = params.get_float("LatSmoothSec") * 0.01
      if not fixed_long_delay:
        long_delay = params.get_float("LongActuatorDelay")*0.01
      vEgoStopping = get_stopping_speed(params)
      camera_yaw_trim_deg = params.get_float("CameraYawTrimDeg") * 0.01
      # eGPU power follows ignition on the vehicle. Keep UI state current when
      # the shared USB hub is connected or removed after modeld starts.
      status_poll.request()

    frames = receive_camera_pair(vipc_client_main, vipc_client_extra if use_extra_client else None)
    if frames is None:
      cloudlog.debug("camera pair unavailable or out of sync")
      if live_switch.phase == LiveSwitch.REQUESTED:
        # withdrawing must not wait for the cameras: an engagement or a stale request ends the request now
        sm.update(0)
        calib_pending = calib_pending or sm.updated['liveCalibration']  # the next sm.update clears the flag
        ack = live_switch.acknowledged(sm, sm['selfdriveState'].enabled or sm['selfdriveState'].active or
                                       sm['carControl'].latActive or sm['carControl'].longActive)
        if ack in ("engaged", "changed", "off", "timeout"):
          cloudlog.warning("internal model live switch withdrawn without camera frames: %s", ack)
          live_switch.withdraw(timed_out=ack == "timeout")
      continue
    buf_main, meta_main, buf_extra, meta_extra = frames

    camera_ready = time.monotonic()
    sm.update(0)
    if hasattr(model, 'update'):
      model.update(sm, meta_main)
    engaged = (sm['selfdriveState'].enabled or sm['selfdriveState'].active or
               sm['carControl'].latActive or sm['carControl'].longActive)
    internal_only = not usbgpu_model_loaded and (model is small_model or (getattr(model, 'small', None) is small_model and
                    not getattr(model, 'active', False) and getattr(model, 'client', None) is None))
    if small_model is not None and live_switch.wanted(frame, engaged, vipc_client_main.width, vipc_client_main.height, internal_only):
      live_switch.request()
    elif small_model is not None and live_switch.wanted_on_jetson(frame, engaged, model):
      live_switch.request()
    elif live_switch.phase == LiveSwitch.REQUESTED:
      ack = live_switch.acknowledged(sm, engaged)
      if ack in ("engaged", "changed", "off", "timeout"):
        cloudlog.warning("internal model live switch withdrawn: %s", ack)
        live_switch.withdraw(timed_out=ack == "timeout")
      elif ack == "go" and live_switch.jetson is not None:
        live_switch.leave_jetson(small_model.history_steps)  # and this frame is the first of its history
      elif ack == "go":
        live_bufs = {'img': buf_main, 'big_img': buf_extra if buf_extra is not None else buf_main}
        switched = live_switch.switch(model, small_model, vipc_client_main.width, vipc_client_main.height,
                                      usbgpu_model_loaded, live_bufs)
        if switched is None:
          live_switch.withdraw()  # nothing was loaded: this frame runs as usual
        else:
          model, small_model, internal_selected = switched
          internal_health = internal_model.HealthTracker(internal_selected)
          gc.collect()  # drop the previous internal model now that nothing references it
          # Receive a fresh camera pair after the load. The frames missed meanwhile still count as a gap (prepare_only
          # on the next frame), and run_count = 0 keeps that gap out of the dropped-frame filter.
          last_vipc_frame_id = meta_main.frame_id
          run_count = 0
          continue
    live_switch.hold_jetlink(model)
    desire = DH.desire
    is_rhd = sm["driverMonitoringState"].isRHD
    frame_id = sm["roadCameraState"].frameId
    v_ego = max(sm["carState"].vEgo, 0.)
    #lat_delay = sm["liveDelay"].lateralDelay + LAT_SMOOTH_SECONDS
    calib_updated, calib_pending = sm.updated["liveCalibration"] or calib_pending, False
    if calib_updated and sm.seen['roadCameraState'] and sm.seen['deviceState']:
      device_from_calib_euler = np.array(sm["liveCalibration"].rpyCalib, dtype=np.float32)

      calib_done = sm["liveCalibration"].calStatus == log.LiveCalibrationData.Status.calibrated
      applied_yaw_trim_deg = camera_yaw_trim_deg if calib_done else 0.0

      if applied_yaw_trim_deg != 0.0:
        device_from_calib_euler[2] -= np.radians(applied_yaw_trim_deg)

      dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]
      model_transform_main = get_warp_matrix(device_from_calib_euler, dc.ecam.intrinsics if main_wide_camera else dc.fcam.intrinsics, False).astype(np.float32)
      has_wide_camera = use_extra_client or main_wide_camera
      model_transform_extra = get_warp_matrix(device_from_calib_euler, dc.ecam.intrinsics if has_wide_camera else dc.fcam.intrinsics, True).astype(np.float32)
      live_calib_seen = True

    traffic_convention = np.zeros(2)
    traffic_convention[int(is_rhd)] = 1

    vec_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    if desire >= 0 and desire < ModelConstants.DESIRE_LEN:
      vec_desire[desire] = 1

    # tracked dropped frames
    vipc_dropped_frames = max(0, meta_main.frame_id - last_vipc_frame_id - 1)
    frames_dropped = frame_dropped_filter.update(min(vipc_dropped_frames, 10))
    if run_count < 10: # let frame drops warm up
      frame_dropped_filter.x = 0.
      frames_dropped = 0.
    run_count = run_count + 1

    frame_drop_ratio = frames_dropped / (1 + frames_dropped)
    prepare_only = vipc_dropped_frames > 0
    if prepare_only:
      cloudlog.error(f"camera dropped {vipc_dropped_frames} frames; advancing model history")

    bufs = {name: buf_extra if 'big' in name else buf_main for name in model.vision_input_names}
    transforms = {name: model_transform_extra if 'big' in name else model_transform_main for name in model.vision_input_names}
    frame_delay = DT_MDL # compensate for time passed since the frame was captured: current_time - timestamp_eof is 50ms on average
    action_delay = DT_MDL / 2 # middle of the interval between model output (current state) and next frame (expected state)
    lat_action_t = lat_delay_dynamic + frame_delay + action_delay
    long_action_t = long_delay + frame_delay + action_delay
    inputs: dict[str, np.ndarray] = {
      'desire_pulse': vec_desire,
      'traffic_convention': traffic_convention,
      # Jetson/eGPU models and plan-only internal models: the delay including LatSmoothSec, as before
      'action_t': np.array([lat_action_t, long_action_t], dtype=np.float32),
      # internal models with an action head (ModelState.bare_action_t): the steering delay alone, as upstream
      'internal_action_t': np.array([lat_delay_base + frame_delay + action_delay, long_action_t], dtype=np.float32),
    }
    inputs.update(map_input.update(model, sm['carState'].vEgo if sm.valid['carState'] else 0.))
    if hasattr(model, 'nav_input_status'):
      model.nav_input_status = map_input.status
    parallax = getattr(model, 'parallax', None)
    if parallax is not None:
      connected = model.client is not None and model.noo is not None
      parallax.observe(connected, connected and model.active, sm, meta_main, meta_extra, device_from_calib_euler, dc)

    mt1 = time.perf_counter()
    camera_age_at_run_ms = (time.monotonic() - meta_main.timestamp_eof * 1e-9) * 1000
    inference_cpu_start = time.thread_time()
    internal_running = model is small_model or (getattr(model, 'small', None) is small_model
                                                and not getattr(model, 'active', False))
    if not prepare_only:
      internal_health.attempt(internal_running)
    try:
      model_output = model.run(bufs, transforms, inputs, prepare_only)
    except Exception as exc:
      if not params.get_bool("UsbGpuActive") or small_model is None:
        if internal_selected is not None:
          internal_model.record_runtime_failure(internal_selected)
        raise
      cloudlog.exception("eGPU model failed, falling back to internal GPU")
      queue_usbgpu_error_tmux(params, "runtime model execution failed")
      params.put_bool("UsbGpuActive", False)
      params.put_bool("UsbGpuStartupFailed", True)
      params.put_bool("UsbGpuLoading", False)
      usbgpu_startup_pending = False
      model = small_model
      if internal_needs_reset:
        model.reset()
        internal_needs_reset = False
      if egpu_recovery is not None:
        try:
          egpu_recovery.failed(exc)
        except Exception:
          cloudlog.exception('eGPU recovery could not be armed')
          egpu_recovery = None
      else:
        log_event('retry_stopped', reason='background recovery unavailable', retry=False, active_model='internal')
      run_count = 0
      # The failed USB wait can outlive this camera buffer by a second. Receive
      # a fresh synchronized pair before running/publishing the internal model.
      # Account for the consumed failed frame; the next frame still performs
      # the ordinary dropped-frame catch-up when required.
      last_vipc_frame_id = meta_main.frame_id
      continue
    mt2 = time.perf_counter()
    # decided after the run: a Jetlink wrapper may have run the Jetson model or fallen back to the internal one
    internal_output = model is small_model or (getattr(model, 'small', None) is small_model and not getattr(model, 'active', False))
    live_switch.produced(internal_output, model_output is not None)
    inference_cpu_ms = (time.thread_time() - inference_cpu_start) * 1000
    model_execution_time = mt2 - mt1
    inference_backend, inference_usbgpu = type(model).__name__, model.usbgpu

    if model_output is not None:
      shadow_payload = model_output.pop('_signal_shadow', None)
      if shadow_payload is not None:
        shadow_client, shadow_sample = shadow_payload
        shadow_client.submit(shadow_sample, meta_main.frame_id, meta_extra.frame_id, meta_main.timestamp_eof)
      modelv2_send = messaging.new_message('modelV2')
      drivingdata_send = messaging.new_message('drivingModelData')
      posenet_send = messaging.new_message('cameraOdometry')

      # the next frame's action_t keeps LatSmoothSec for every backend (inputs['action_t']); only the action head of an
      # internal model takes the bare delay (inputs['internal_action_t']) and no smoothing of its output
      lat_smooth_input, y_std_1s, lat_smooth_extra = get_lat_smooth_seconds_dynamic(model_output, lat_smooth_seconds)
      lat_delay_base = custom_lat_delay if custom_lat_delay > 0.0 else sm["liveDelay"].lateralDelay
      lat_delay_dynamic = lat_delay_base + lat_smooth_input
      lat_smooth_seconds_dynamic = lat_smoothing_for_output(model_output, lat_smooth_seconds, internal_output)[0]

      noo = model_output.pop('_noo', None)  # Springbok NOO v8 drives (jetlink/noo_v8.py)
      action = get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego, lat_smooth_seconds_dynamic, vEgoStopping,
                                     ACTION_MIN_SPEED if noo is None else noo.MIN_SPEED)
      if noo is not None and (noo_curvature := noo.take()) is not None:
        action.desiredCurvature = noo_curvature
      if parallax is not None:
        parallax.write(action, None if noo is None else noo.noo)
      prev_action = action
      model_output_valid = live_calib_seen and getattr(model, 'output_valid', True)
      fill_model_msg(modelv2_send, model_output, action,
                     publish_state, meta_main.frame_id, meta_extra.frame_id, frame_id,
                     frame_drop_ratio, meta_main.timestamp_eof, model_execution_time, model_output_valid)

      desire_state = modelv2_send.modelV2.meta.desireState
      l_lane_change_prob = desire_state[log.Desire.laneChangeLeft]
      r_lane_change_prob = desire_state[log.Desire.laneChangeRight]
      lane_change_prob = l_lane_change_prob + r_lane_change_prob
      car_state = sm['carState']
      stock_sample_fresh = sm.valid['carState'] and sm.alive['carState'] and stock_lane_sample_fresh(car_state)
      DH.model_drives(getattr(model, 'active', False) is True, desire_history_clearable(model, usbgpu_model_loaded))
      if DH.pass_nudge is not None:
        DH.pass_nudge.model_valid = model_output_valid and not vipc_dropped_frames
      _ind_valid = (model_output_valid and not vipc_dropped_frames and sm.valid['carState'] and sm.alive['carState'] and
                    car_state.canValid and time.monotonic() - sm.recv_time['carState'] < .35)
      _long_ok = bool(_ind_valid and sm.valid['carControl'] and sm.alive['carControl'] and
                      time.monotonic() - sm.recv_time['carControl'] < .35 and sm['carControl'].longActive)
      DH.update(car_state, modelv2_send.modelV2, sm['carControl'].latActive, lane_change_prob,
                sm['carrotMan'], sm['radarState'], stock_sample_fresh=stock_sample_fresh,
                carrot_fresh=sm.seen['carrotMan'] and time.monotonic() - sm.recv_time['carrotMan'] < .5,
                radar_fresh=sm.valid['radarState'] and sm.alive['radarState'] and time.monotonic() - sm.recv_time['radarState'] < .35,
                road_view=road_view(sm['roadMarks'] if sm.seen['roadMarks'] else None, meta_main.timestamp_eof),
                long_active=_long_ok)
      if DH.bsm_aborted:
        # the model's next run must not see the lane-change pulse, or it keeps changing lanes (the desire is a pulse)
        try:
          cleared = clear_model_desire_history(model)
        except Exception:
          cloudlog.exception("LaneChangeBsmAbort: clearing the model desire history failed")
          cleared = False
        if cleared:
          DH.bsm_abort_commit()         # only now does the change end (state off, notice, same-side block)
        else:
          cloudlog.error("LaneChangeBsmAbort: model desire history not cleared")
          DH.bsm_abort_clear_failed()   # the model carries on, and so does the change
      modelv2_send.modelV2.meta.laneChangeState = DH.lane_change_state
      modelv2_send.modelV2.meta.laneChangeDirection = DH.lane_change_direction
      modelv2_send.modelV2.meta.desireLog = DH.desireLog #carrot
      modelv2_send.modelV2.meta.laneChangeBlinkerHold = DH.blinker_hold_direction
      if DH.pass_nudge is not None:
        DH.pass_nudge.write_meta(modelv2_send.modelV2.meta)
      modelv2_send.modelV2.meta.leverTurn = DH.lever_turn
      modelv2_send.modelV2.meta.laneChangeBsmAbort = DH.bsm_abort_alert
      modelv2_send.modelV2.meta.autoLaneChange = DH.auto_change
      # The model may go over to the next lane on its own: the lamp and a message (ModelLaneMove). Only from fresh messages.
      steers = model_output_valid and all(sm.valid[s] and sm.alive[s] for s in ('carState', 'carControl')) and \
        sm['carControl'].latActive and not (sm.alive['controlsState'] and sm['controlsState'].activeLaneLine)   # the lines steer
      route = sm['carrotMan'] if sm.seen['carrotMan'] and sm.valid['carrotMan'] and time.monotonic() - sm.recv_time['carrotMan'] < .5 else None
      modelv2_send.modelV2.meta.modelLaneChange = lane_move.update(
        modelv2_send.modelV2, car_state, steers, DH.nobody_asks('none' if route is None else route.atcType),
        0 if route is None else route.xTurnInfo, 0. if route is None else route.xDistToTurn) or 'none'
      modelv2_send.modelV2.meta.autoLaneChangeWaits = DH.auto_change_waits
      modelv2_send.modelV2.meta.autoLaneChangePosts = DH.posts_ahead or DH.bsm_abort_posts and DH.bsm_abort_alert != log.LaneChangeDirection.none
      _now_mono = time.monotonic()
      _now_boot_ns = lane_boottime_ns()
      _pose = sm['livePose']
      _pose_yaw_rate = (
        float(_pose.angularVelocityDevice.z)
        if sm.valid['livePose'] and sm.alive['livePose'] and 0 <= _now_mono - sm.recv_time['livePose'] < .2
        and _pose.inputsOK and _pose.sensorsOK and 0 <= _now_boot_ns - sm.logMonoTime['livePose'] < 200_000_000
        and _pose.posenetOK and _pose.angularVelocityDevice.valid
        else (float(car_state.yawRate) if _ind_valid and math.isfinite(car_state.yawRate) and car_state.yawRate != 0.0 else None)
      )
      DH.update_external_indicators(
        car_state, modelv2_send.modelV2, sm['carControl'].latActive, sm['carrotMan'],
        carrot_fresh=sm.seen['carrotMan'] and _now_mono - sm.recv_time['carrotMan'] < .5,
        indicator_valid=_ind_valid, indicator_curvature=float(action.desiredCurvature),
        indicator_yaw_rate=_pose_yaw_rate if _ind_valid else None,
        long_active=_long_ok,
      )
      modelv2_send.modelV2.meta.autoTurnSignal = DH.auto_turn_signal
      modelv2_send.modelV2.meta.autoTurnSignalLaneChange = DH.auto_turn_signal_lane_change
      modelv2_send.modelV2.meta.manualLaneIndicator = DH.boundary_indicator.request_direction
      modelv2_send.modelV2.meta.manualLaneIndicatorMonoTime = int(DH.boundary_indicator.request_time * 1e9)
      _obs = DH.model_indicator.active
      modelv2_send.modelV2.meta.observedIndicator = _obs.direction if _obs else 0
      modelv2_send.modelV2.meta.observedIndicatorMonoTime = int(DH.model_indicator.request_time * 1e9)
      modelv2_send.modelV2.meta.observedIndicatorSource = DH.model_indicator.reason
      modelv2_send.modelV2.meta.indicatorIsolationMask = DH.boundary_indicator.blocked
      modelv2_send.modelV2.meta.indicatorJournalMonoTime = int(DH.indicator_journal_time * 1e9)
      _prep = DH.model_indicator.candidate
      if _prep and not (DH.model_path_indicator_enabled if _prep[1] == 'model_path' else DH.model_desire_indicator_enabled):
        _prep = None
      if DH.boundary_indicator_enabled and DH.boundary_indicator.episode:
        _prep = (DH.boundary_indicator.episode['direction'], 'manual')
      if DH.manual_turn_indicator_enabled and DH.model_indicator.manual_turn.candidate:
        _prep = DH.model_indicator.manual_turn.candidate
      modelv2_send.modelV2.meta.indicatorPrepareDirection = _prep[0] if _prep and not _obs else 0
      modelv2_send.modelV2.meta.indicatorPrepareSource = _prep[1] if _prep and not _obs else ''
      drivingdata_send.drivingModelData.meta.laneChangeState = DH.lane_change_state
      drivingdata_send.drivingModelData.meta.laneChangeDirection = DH.lane_change_direction

      modelv2_send.modelV2.meta.laneWidthLeft = float(DH.left.lane_width)
      modelv2_send.modelV2.meta.laneWidthRight = float(DH.right.lane_width)
      modelv2_send.modelV2.meta.distanceToRoadEdgeLeft = float(DH.left.dist_to_edge)
      modelv2_send.modelV2.meta.distanceToRoadEdgeRight = float(DH.right.dist_to_edge)
      modelv2_send.modelV2.meta.desire = DH.desire
      if hipass is not None and hipass.mode:
        hipass.observe(modelv2_send.modelV2, sm, meta_main, meta_extra, buf_extra, model_transform_extra,
                       _ind_valid and calib_done and not prepare_only and model_output_valid, _now_boot_ns)
      if turn_guide is not None and turn_guide.mode:
        turn_guide.observe(modelv2_send.modelV2, sm, meta_main, meta_extra, buf_extra, model_transform_extra, _pose_yaw_rate,
                           _ind_valid and calib_done and not prepare_only, _now_boot_ns,
                           lane_est=getattr(DH, "lane_position", None))
      modelv2_send.modelV2.meta.laneChangeProb = DH.lane_change_ll_prob
      # Retain the wire field for older log/replay readers; this limiter is retired.
      modelv2_send.modelV2.meta.modelTurnSpeed = 200.0
      modelv2_send.modelV2.meta.laneChangeAvailableLeft = DH.lane_change_available_left
      modelv2_send.modelV2.meta.laneChangeAvailableRight = DH.lane_change_available_right
      modelv2_send.modelV2.meta.laneChangeObstacleLeft = DH.lane_change_obstacle_left
      modelv2_send.modelV2.meta.laneChangeObstacleRight = DH.lane_change_obstacle_right
      if model_output_valid and not prepare_only:
        map_input.write_model_meta(modelv2_send.modelV2.meta, external_output=not internal_output)

      mt3 = time.perf_counter()
      drivingdata_send.drivingModelData.modelExecutionTime = mt3 - mt1

      # Slow PC inference can exceed locationd's rewind window. The simulator
      # pose represents current simulated motion, so timestamp it at publish.
      pose_timestamp_eof = time.monotonic_ns() if SIMULATION else meta_main.timestamp_eof
      fill_pose_msg(posenet_send, model_output, meta_main.frame_id, vipc_dropped_frames, pose_timestamp_eof, model_output_valid)
      pm.send('modelV2', modelv2_send)
      pm.send('cameraOdometry', posenet_send)
      # only a summary of modelV2, so what planning and localization wait for goes out first
      fill_driving_model_data(drivingdata_send, modelv2_send, model_output['plan'])
      pm.send('drivingModelData', drivingdata_send)
      internal_health.publish(model is small_model or (getattr(model, 'small', None) is small_model
                                                       and not getattr(model, 'active', False)))
      if usbgpu_startup_pending:
        # Clear only after all first-frame outputs are on the bus so selfdrived
        # cannot observe "ready" before modelV2 and its dependants can run.
        params.put_bool("UsbGpuLoading", False)
        usbgpu_startup_pending = False
        cloudlog.warning("eGPU first model output published; startup complete")
        log_event('live_output_resumed', frame_id=meta_main.frame_id, active_model='eGPU')
    last_vipc_frame_id = meta_main.frame_id
    if egpu_recovery is not None and model is small_model:
      try:
        # Observe actual publication and full post-camera work, not just a
        # successful GPU call. Recovery never supplies a substitute prediction.
        now = time.monotonic()
        healthy_output = (model_output is not None and modelv2_send.valid and
                          0 <= now - meta_main.timestamp_eof * 1e-9 < .15)
        egpu_recovery.observe(healthy_output, now - camera_ready, vipc_dropped_frames)
        recovered = egpu_recovery.tick(sm, params.get_bool('UsbGpuPresent'))
        if recovered is not None:
          model = recovered
          internal_needs_reset = True
          params.put_bool('UsbGpuStartupFailed', False)
          params.put_bool('UsbGpuActive', True)
          params.put_bool('UsbGpuLoading', True)
          usbgpu_startup_pending = True
          run_count = 0
          cloudlog.warning('eGPU recovered; selected at the Jetlink transition gate')
      except Exception:
        cloudlog.exception('eGPU recovery disabled; retaining internal model')
        if egpu_recovery.task is not None:
          egpu_recovery.task.cancel.set()
        egpu_recovery = None
    diagnostics.record(
      context={'backend': inference_backend, 'usbgpu': inference_usbgpu, 'frame_id': meta_main.frame_id},
      camera_wait_ms=(camera_ready - loop_start) * 1000,
      camera_age_at_run_ms=camera_age_at_run_ms,
      inference_ms=model_execution_time * 1000, inference_thread_cpu_ms=inference_cpu_ms,
      postprocess_ms=(time.perf_counter() - mt2) * 1000,
      loop_ms=(time.monotonic() - loop_start) * 1000, thread_cpu_ms=(time.thread_time() - cpu_start) * 1000,
      dropped_frames=vipc_dropped_frames, published=int(model_output is not None),
    )


if __name__ == "__main__":
  try:
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo', action='store_true', help='A boolean for demo mode.')
    args = parser.parse_args()
    main(demo=args.demo)
  except KeyboardInterrupt:
    cloudlog.warning("got SIGINT")
