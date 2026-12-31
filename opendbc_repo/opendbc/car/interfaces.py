from collections import deque
import json
import os
import numpy as np
import time
import tomllib
import math
from abc import abstractmethod, ABC
from difflib import SequenceMatcher
from enum import StrEnum
from typing import Any, NamedTuple
from collections.abc import Callable
from functools import cache

from opendbc.car import DT_CTRL, apply_hysteresis, gen_empty_fingerprint, scale_rot_inertia, scale_tire_stiffness, get_friction, STD_CARGO_KG
from opendbc.car import structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.common.basedir import BASEDIR
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.common.simple_kalman import KF1D, get_kalman_gain
from opendbc.car.values import PLATFORMS
from opendbc.car.gm.values import GMFlags
from opendbc.car.radar_tracks import MyTrack as MyTrack, estimate_radar_jerk as estimate_radar_jerk
from opendbc.can import CANParser

from openpilot.common.params import Params

GearShifter = structs.CarState.GearShifter
ButtonType = structs.CarState.ButtonEvent.Type

V_CRUISE_MAX = 145
MAX_CTRL_SPEED = (V_CRUISE_MAX + 4) * CV.KPH_TO_MS
ACCEL_MAX = 2.5
ACCEL_MIN = -4.0 #3.5
FRICTION_THRESHOLD = 0.3

NEURAL_PARAMS_PATH = os.path.join(BASEDIR, 'torque_data/neural_ff_weights.json')
TORQUE_NN_MODEL_PATH = os.path.join(BASEDIR, 'torque_data/lat_models')
# Experimental, explicit donor models; never substitute vehicle or safety parameters.
# The Bolt No-ACC (CHEVROLET_BOLT_CC) shares the Bolt EUV's specs and torque substitute (substitute.toml) but has no NNFF
# model of its own. In two Bolt EUV No-ACC rlogs (2026-11-17) the torque steady curves actually needed was 1.50-1.64x
# comma's NN feedforward and 1.05-1.12x the Bolt EUV NNFF model's, so with NNFF on it borrows that model (user request).
# Its fingerprint also covers the Bolt EV 2017-23 No-ACC, for which the donor is untested. The Bolt ACC with pedal
# (CHEVROLET_BOLT_ACC_PEDAL) is the same car and steering, so it borrows the same model.
# Every other Chevrolet without an NNFF model of its own borrows the Trailblazer's, as the Traverse does (user request
# 2026-11-19: the Malibu ASCM harness first, then every Chevrolet without NNFF, as the user's StarPilot fork does for the
# Malibus). Whether that model suits these cars' steering is untested.
TRAILBLAZER_NNFF_BORROWERS = ("CHEVROLET_TRAVERSE", "CHEVROLET_MALIBU", "CHEVROLET_MALIBU_CC", "CHEVROLET_MALIBU_ASCM",
                              "CHEVROLET_VOLT_2019", "CHEVROLET_VOLT_CC", "CHEVROLET_TRAILBLAZER_CC", "CHEVROLET_TRAX")
NNFF_MODEL_SUBSTITUTES = {**{car: "CHEVROLET_TRAILBLAZER" for car in TRAILBLAZER_NNFF_BORROWERS},
                          "CHEVROLET_BOLT_CC": "CHEVROLET_BOLT_EUV", "CHEVROLET_BOLT_ACC_PEDAL": "CHEVROLET_BOLT_EUV"}
# With NNFF on and a model present these use NNFF before comma's own NN feedforward, as FrogPilot does (it picks its
# NNFF whenever it has a model; user request 2026-11-15). Every other car with comma's NN keeps comma's path.
# The Bolt CC and the Bolt ACC with pedal join them with their substitute model (user request 2026-11-17).
NNFF_OVER_COMMA_NN = ("CHEVROLET_BOLT_EUV", "CHEVROLET_VOLT", "CHEVROLET_BOLT_CC", "CHEVROLET_BOLT_ACC_PEDAL")

# Chevrolet steering feed-forward choice (Carrot Web ChevroletSteerFF, user request 2026-11-21). 0 keeps the NNFF toggle
# and the per-car models above. 1 and 2 run NNFF with the Trailblazer or the Volt 2017-18 model whatever the NNFF toggle
# says, ahead of comma's own NN. 3 runs the plain torque controller with the Volt 2017-18 torque values and no NNFF or
# comma NN: the values upstream and StarPilot give the Malibus. Why: in a 2026-11-21 Malibu ASCM rlog the steering held
# while the torque rose and then let go, and the Trailblazer model answers a lateral accel error with 1/4-1/6 of the
# Volt model's friction torque (steady torque within about 10%). Only CHEVROLET_ platforms; read when the car starts.
CHEVROLET_STEER_FF_PARAM = "ChevroletSteerFF"
CHEVROLET_STEER_FF_NNFF_MODELS = {1: "CHEVROLET_TRAILBLAZER", 2: "CHEVROLET_VOLT"}
CHEVROLET_STEER_FF_LINEAR = 3
CHEVROLET_STEER_FF_LINEAR_TORQUE = "CHEVROLET_VOLT"
# get_params() records the choice in CarParams.flags; the interface reads it back from there, never from the live
# setting, because controlsd rebuilds the interface from the saved CarParams and the user may have changed the setting
# since (Codex review 2026-11-21: 0 -> 3 left the Traverse torque values under the linear path).
CHEVROLET_STEER_FF_FLAGS = {1: GMFlags.STEER_FF_TRAILBLAZER_NNFF, 2: GMFlags.STEER_FF_VOLT_NNFF,
                            3: GMFlags.STEER_FF_VOLT_LINEAR}


def get_chevrolet_steer_ff(car) -> int:
  """The Carrot Web steering feed-forward choice that applies to this car: 0 (default) unless it is a Chevrolet."""
  if not str(car).startswith("CHEVROLET_"):
    return 0
  try:
    choice = Params().get_int(CHEVROLET_STEER_FF_PARAM)
  except Exception:  # an unknown key (params not rebuilt yet) must never stop the car interface from starting
    return 0
  return choice if choice in (*CHEVROLET_STEER_FF_NNFF_MODELS, CHEVROLET_STEER_FF_LINEAR) else 0


def chevrolet_steer_ff_from_cp(CP) -> int:
  """The choice these CarParams were built with; 0 unless a Chevrolet carries exactly one choice flag."""
  if not str(CP.carFingerprint).startswith("CHEVROLET_"):
    return 0
  chosen = [choice for choice, flag in CHEVROLET_STEER_FF_FLAGS.items() if CP.flags & flag]
  return chosen[0] if len(chosen) == 1 else 0

TORQUE_PARAMS_PATH = os.path.join(BASEDIR, 'torque_data/params.toml')
TORQUE_OVERRIDE_PATH = os.path.join(BASEDIR, 'torque_data/override.toml')
TORQUE_SUBSTITUTE_PATH = os.path.join(BASEDIR, 'torque_data/substitute.toml')

GEAR_SHIFTER_MAP: dict[str, structs.CarState.GearShifter] = {
  'P': GearShifter.park, 'PARK': GearShifter.park,
  'R': GearShifter.reverse, 'REVERSE': GearShifter.reverse,
  'N': GearShifter.neutral, 'NEUTRAL': GearShifter.neutral,
  'E': GearShifter.eco, 'ECO': GearShifter.eco,
  'T': GearShifter.manumatic, 'MANUAL': GearShifter.manumatic,
  'D': GearShifter.drive, 'DRIVE': GearShifter.drive,
  'S': GearShifter.sport, 'SPORT': GearShifter.sport,
  'L': GearShifter.low, 'LOW': GearShifter.low,
  'B': GearShifter.brake, 'BRAKE': GearShifter.brake,
}

def similarity(s1: str, s2: str) -> float:
  return SequenceMatcher(None, s1, s2).ratio()

class LatControlInputs(NamedTuple):
  lateral_acceleration: float
  roll_compensation: float
  vego: float
  aego: float


TorqueFromLateralAccelCallbackType = Callable[[LatControlInputs, structs.CarParams.LateralTorqueTuning, float, float, bool, bool], float]


@cache
def get_torque_params():
  with open(TORQUE_SUBSTITUTE_PATH, 'rb') as f:
    sub = tomllib.load(f)
  with open(TORQUE_PARAMS_PATH, 'rb') as f:
    params = tomllib.load(f)
  with open(TORQUE_OVERRIDE_PATH, 'rb') as f:
    override = tomllib.load(f)

  torque_params = {}
  for candidate in (sub.keys() | params.keys() | override.keys()) - {'legend'}:
    if sum([candidate in x for x in [sub, params, override]]) > 1:
      raise RuntimeError(f'{candidate} is defined twice in torque config')

    sub_candidate = sub.get(candidate, candidate)

    if sub_candidate in override:
      out = override[sub_candidate]
    elif sub_candidate in params:
      out = params[sub_candidate]
    else:
      raise NotImplementedError(f"Did not find torque params for {sub_candidate}")

    torque_params[sub_candidate] = {key: out[i] for i, key in enumerate(params['legend'])}
    if candidate in sub:
      torque_params[candidate] = torque_params[sub_candidate]

  return torque_params

# Twilsonco's Lateral Neural Network Feedforward
class FluxModel:
  # dict used to rename activation functions whose names aren't valid python identifiers
  activation_function_names = {'σ': 'sigmoid'}
  def __init__(self, params_file, zero_bias=False):
    with open(params_file, "r") as f:
      params = json.load(f)

    self.model_id = params.get("current_date_and_time", "")
    self.input_size = params["input_size"]
    self.output_size = params["output_size"]
    self.input_mean = np.array(params["input_mean"], dtype=np.float32).T
    self.input_std = np.array(params["input_std"], dtype=np.float32).T
    self.layers = []
    self.friction_override = False

    for layer_params in params["layers"]:
      W = np.array(layer_params[next(key for key in layer_params.keys() if key.endswith('_W'))], dtype=np.float32).T
      b = np.array(layer_params[next(key for key in layer_params.keys() if key.endswith('_b'))], dtype=np.float32).T
      if zero_bias:
        b = np.zeros_like(b)
      activation = layer_params["activation"]
      for k, v in self.activation_function_names.items():
        activation = activation.replace(k, v)
      self.layers.append((W, b, activation))

    self.validate_layers()
    self.check_for_friction_override()

  # Begin activation functions.
  # These are called by name using the keys in the model json file
  @staticmethod
  def sigmoid(x):
    return 1 / (1 + np.exp(-x))

  @staticmethod
  def identity(x):
    return x
  # End activation functions

  def forward(self, x):
    for W, b, activation in self.layers:
      x = getattr(self, activation)(x.dot(W) + b)
    return x

  def evaluate(self, input_array):
    in_len = len(input_array)
    if in_len != self.input_size:
      # If the input is length 2-4, then it's a simplified evaluation.
      # In that case, need to add on zeros to fill out the input array to match the correct length.
      if 2 <= in_len:
        input_array = input_array + [0] * (self.input_size - in_len)
      else:
        raise ValueError(f"Input array length {len(input_array)} must be length 2 or greater")

    input_array = np.array(input_array, dtype=np.float32)

    # Rescale the input array using the input_mean and input_std
    input_array = (input_array - self.input_mean) / self.input_std

    output_array = self.forward(input_array)

    return float(output_array[0, 0])

  def validate_layers(self):
    for W, b, activation in self.layers:
      if not hasattr(self, activation):
        raise ValueError(f"Unknown activation: {activation}")

  def check_for_friction_override(self):
    y = self.evaluate([10.0, 0.0, 0.2])
    self.friction_override = (y < 0.1)

def get_nn_model_path(car, eps_firmware, *, allow_substitute=False) -> str | None:
  def check_nn_path(check_model):
    model_path = None
    max_similarity = -1.0
    for f in os.listdir(TORQUE_NN_MODEL_PATH):
      if f.endswith(".json"):
        model = f.replace(".json", "").replace(f"{TORQUE_NN_MODEL_PATH}/", "")
        similarity_score = similarity(model, check_model)
        if similarity_score > max_similarity:
          max_similarity = similarity_score
          model_path = os.path.join(TORQUE_NN_MODEL_PATH, f)
    return model_path, max_similarity

  #car1 = car.replace('_', ' ')
  #car1 = car1.replace(' HEV', ' HYBRID')
  #car = car1.replace('EV ', 'ELECTRIC ')
  print("########get_nn_model_path :", car, eps_firmware)
  if len(eps_firmware) > 3:
    eps_firmware = eps_firmware.replace("\\", "")
    check_model = f"{car} {eps_firmware}"
  else:
    check_model = car
  model_path, max_similarity = check_nn_path(check_model)
  if model_path is None or car not in model_path or 0.0 <= max_similarity < 0.9:
    check_model = car
    model_path, max_similarity = check_nn_path(check_model)
    if model_path is None or car not in model_path or 0.0 <= max_similarity < 0.9:
      model_path = None
  if model_path is None and allow_substitute:
    substitute = NNFF_MODEL_SUBSTITUTES.get(car)
    if substitute is not None:
      substitute_path = os.path.join(TORQUE_NN_MODEL_PATH, f"{substitute}.json")
      if os.path.isfile(substitute_path):
        model_path = substitute_path
  return model_path

def get_nn_model(car, eps_firmware, *, allow_substitute=False) -> FluxModel | None:
  model = get_nn_model_path(car, eps_firmware, allow_substitute=allow_substitute)
  if model is not None:
    model = FluxModel(model)
  return model

# generic car and radar interfaces
class RadarInterfaceBase(ABC):
  def __init__(self, CP: structs.CarParams):
    self.CP = CP
    self.rcp = None
    self.tracks: dict[int, MyTrack] = {}
    self.pts: dict[int, structs.RadarData.RadarPoint] = {}
    self.frame = 0
    delay = CP.radarDelay
    self.v_ego_hist = deque([0.0], maxlen=int(round(delay / DT_CTRL)) + 1)
    self.v_ego = 0.0
    self.a_ego_hist = deque([0.0], maxlen=int(round(delay / DT_CTRL)) + 1)
    self.a_ego = 0.0
    self.last_timestamp = None
    self.dt = None

    self.init_samples = []
    self.init_done = False

  def estimate_dt(self, rcv_time):
    if self.CP.radarTimeStep > 0.0:
      self.dt = self.CP.radarTimeStep
      self.init_done = True
      print(f"Using radar dt: {self.dt} sec")
    elif len(self.init_samples) > 100:
      estimated_dt = np.mean(np.diff(self.init_samples[50:]))
      self.dt = estimated_dt
      self.init_done = True
      print(f"Estimated radar dt: {self.dt} sec")
    else:
      self.init_samples.append(rcv_time)

     
  def update_carrot(self, v_ego, a_ego, rcv_time, can_packets: list[tuple[int, list[CanData]]]) -> structs.RadarDataT | None:
    self.v_ego_hist.append(v_ego)
    self.v_ego = self.v_ego_hist[0]
    self.a_ego_hist.append(a_ego)
    self.a_ego = self.a_ego_hist[0]
    ret = self.update(can_packets)

    if ret is not None:
      if not self.init_done:
        self.estimate_dt(rcv_time)
        return None

      new_tracks = {}
      for addr, radar_point in self.pts.items():
        track_id = radar_point.trackId
        if track_id not in self.tracks:
          new_tracks[track_id] = MyTrack(track_id, radar_point, self.dt)
        else:
          new_tracks[track_id] = self.tracks[track_id]
        new_tracks[track_id].update(radar_point, self.a_ego)

        new_tracks[track_id].write_acceleration(radar_point)
        radar_point.yRel = float(new_tracks[track_id].yRel)
        radar_point.yvRel = float(new_tracks[track_id].yvRel)
                
      self.tracks = new_tracks
      # RadarInterface.update() may already have copied self.pts into the
      # Cap'n Proto result. Refresh that copy after this frame's track update;
      # otherwise current distance/speed are paired with last frame's dynamics.
      # Keep the interface's selected point set, order, and raw metadata intact.
      for radar_point in ret.points:
        track = self.tracks.get(radar_point.trackId)
        if track is not None:
          track.write_acceleration(radar_point)
      """
      if self.last_timestamp is not None:
        print(f"dt1 = {rcv_time - self.last_timestamp:.6f}")
      if self.last_timestamp is not None and (rcv_time - self.last_timestamp) < 0.045:  # 0.05 - 0.005
        if self.last_timestamp is not None:
          print(f"dt3 = {rcv_time - self.last_timestamp:.6f}")
        return None
      if self.last_timestamp is not None:
        print(f"dt2 = {rcv_time - self.last_timestamp:.6f}")
      self.last_timestamp = rcv_time
      """
    return ret

  def update(self, can_packets: list[tuple[int, list[CanData]]]) -> structs.RadarDataT | None:
    self.frame += 1
    if (self.frame % 5) == 0:  # 20 Hz is very standard
      return structs.RadarData()
    return None


class CarInterfaceBase(ABC):
  CarState: 'CarStateBase'
  CarController: 'CarControllerBase'
  RadarInterface: 'RadarInterfaceBase' = RadarInterfaceBase

  def __init__(self, CP: structs.CarParams):
    self.CP = CP

    self.frame = 0
    self.v_ego_cluster_seen = False

    self.CS: CarStateBase = self.CarState(CP)
    self.can_parsers: dict[StrEnum, CANParser] = self.CS.get_can_parsers(CP)

    dbc_names = {bus: cp.dbc_name for bus, cp in self.can_parsers.items()}
    self.CC: CarControllerBase = self.CarController(dbc_names, CP)

    Params().put_int('LongitudinalPersonalityMax', 3)
    eps_firmware = str(next((fw.fwVersion for fw in CP.carFw if fw.ecu == "eps"), ""))

    # The choice CP was built with, not the live setting; the GM interface's torque_from_lateral_accel() reads it too.
    self.chevrolet_steer_ff = chevrolet_steer_ff_from_cp(CP)
    if self.chevrolet_steer_ff in CHEVROLET_STEER_FF_NNFF_MODELS:
      model_name = CHEVROLET_STEER_FF_NNFF_MODELS[self.chevrolet_steer_ff]
      self.lat_torque_nn_model = FluxModel(os.path.join(TORQUE_NN_MODEL_PATH, f"{model_name}.json"))
      self.use_nnff = True
      self.use_nnff_lite = False
    elif self.chevrolet_steer_ff == CHEVROLET_STEER_FF_LINEAR:
      self.lat_torque_nn_model = None
      self.use_nnff = False
      self.use_nnff_lite = Params().get_bool("NNFFLite")
    else:
      comma_nnff_supported = self.check_comma_nn_ff_support(CP.carFingerprint)
      nnff_supported = self.initialize_lat_torque_nn(CP.carFingerprint, eps_firmware)

      comma_first = comma_nnff_supported and CP.carFingerprint not in NNFF_OVER_COMMA_NN
      self.use_nnff = not comma_first and nnff_supported and Params().get_bool("NNFF")
      self.use_nnff_lite = not self.use_nnff and Params().get_bool("NNFFLite")

  def get_ff_nn(self, x):
    return self.lat_torque_nn_model.evaluate(x)

  def check_comma_nn_ff_support(self, car):
    with open(NEURAL_PARAMS_PATH, 'r') as file:
      data = json.load(file)
    return car in data

  def initialize_lat_torque_nn(self, car, eps_firmware) -> bool:
    self.lat_torque_nn_model = get_nn_model(car, eps_firmware, allow_substitute=Params().get_bool("NNFF"))
    return self.lat_torque_nn_model is not None
    

  def apply(self, c: structs.CarControl, now_nanos: int | None = None, model_v2=None, radar_state=None) -> tuple[structs.CarControl.Actuators, list[CanData]]:
    if now_nanos is None:
      now_nanos = int(time.monotonic() * 1e9)
    self.CS.modelV2 = model_v2
    self.CS.radarState = radar_state
    return self.CC.update(c, self.CS, now_nanos)

  @staticmethod
  def get_pid_accel_limits(CP, current_speed, cruise_speed):
    return ACCEL_MIN, ACCEL_MAX

  @classmethod
  def get_non_essential_params(cls, candidate: str) -> structs.CarParams:
    """
    Parameters essential to controlling the car may be incomplete or wrong without FW versions or fingerprints.
    """
    return cls.get_params(candidate, gen_empty_fingerprint(), list(), False, False, False)

  @classmethod
  def get_params(cls, candidate: str, fingerprint: dict[int, dict[int, int]], car_fw: list[structs.CarParams.CarFw],
                 alpha_long: bool, is_release: bool, docs: bool) -> structs.CarParams:
    ret = CarInterfaceBase.get_std_params(candidate)

    platform = PLATFORMS[candidate]
    ret.mass = platform.config.specs.mass
    ret.wheelbase = platform.config.specs.wheelbase
    ret.steerRatio = platform.config.specs.steerRatio
    ret.centerToFront = ret.wheelbase * platform.config.specs.centerToFrontRatio
    ret.minEnableSpeed = platform.config.specs.minEnableSpeed
    ret.minSteerSpeed = platform.config.specs.minSteerSpeed
    ret.tireStiffnessFactor = platform.config.specs.tireStiffnessFactor
    ret.flags |= int(platform.config.flags)

    ret = cls._get_params(ret, candidate, fingerprint, car_fw, alpha_long, is_release, docs)
   
    # Enable torque controller for all cars that do not use angle based steering
    steer_ff = get_chevrolet_steer_ff(candidate)
    if steer_ff and ret.steerControlType != structs.CarParams.SteerControlType.angle:
      ret.flags |= int(CHEVROLET_STEER_FF_FLAGS[steer_ff])   # the interface reads the choice back from CarParams
    if ret.steerControlType != structs.CarParams.SteerControlType.angle and steer_ff == CHEVROLET_STEER_FF_LINEAR:
      # No NNFF: the torque controller with the Volt 2017-18 latAccelFactor and friction. Drop any model name an
      # earlier build left, so the screen shows no NNFF and no startup notice (Codex review)
      CarInterfaceBase.configure_torque_tune(CHEVROLET_STEER_FF_LINEAR_TORQUE, ret.lateralTuning)
      Params().remove("NNFFModelName")
    elif ret.steerControlType != structs.CarParams.SteerControlType.angle and steer_ff in CHEVROLET_STEER_FF_NNFF_MODELS:
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)
      Params().put_nonblocking("NNFFModelName", f"{CHEVROLET_STEER_FF_NNFF_MODELS[steer_ff].replace('_', ' ')} (selected)")
    elif ret.steerControlType != structs.CarParams.SteerControlType.angle and Params().get_bool("NNFF"):
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)
      eps_firmware = str(next((fw.fwVersion for fw in car_fw if fw.ecu == "eps"), ""))
      model = get_nn_model_path(candidate, eps_firmware, allow_substitute=True)
      if model is not None:
        model_name = candidate.replace("_", " ")
        substitute = NNFF_MODEL_SUBSTITUTES.get(candidate)
        if substitute is not None and os.path.basename(model) == f"{substitute}.json":
          model_name = f"{substitute.replace('_', ' ')} (substitute)"
        Params().put_nonblocking("NNFFModelName", model_name)
        print(f"NNFF loaded... {model}")
    

    # Not on GM: a Bolt EUV with it on put out nothing for the requests at 2-8 km/h (rlog 00000116, 2026-12-24: 9 s,
    # delivered torque 0, no fault), so all it did was take the alert away that says so.
    if Params().get_bool("DisableMinSteerSpeed") and ret.brand != "gm":
      ret.minSteerSpeed = 0.

    # Vehicle mass is published curb weight plus assumed payload such as a human driver; notCars have no assumed payload
    if not ret.notCar:
      ret.mass = ret.mass + STD_CARGO_KG

    # Set params dependent on values set by the car interface
    ret.rotationalInertia = scale_rot_inertia(ret.mass, ret.wheelbase)
    ret.tireStiffnessFront, ret.tireStiffnessRear = scale_tire_stiffness(ret.mass, ret.wheelbase, ret.centerToFront, ret.tireStiffnessFactor)

    return ret

  @staticmethod
  @abstractmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint: dict[int, dict[int, int]],
                  car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release: bool, docs: bool) -> structs.CarParams:
    raise NotImplementedError

  @staticmethod
  def late_fingerprint_messages(candidate: str, fingerprint: dict[int, dict[int, int]]) -> dict[int, set[int]]:
    """Messages that _get_params decides on but that may start after the CAN fingerprint window, still missing from
    fingerprint, as {bus: addresses}. get_car keeps reading CAN for these for a few more seconds; empty decides now."""
    return {}

  @staticmethod
  def init(CP: structs.CarParams, can_recv: CanRecvCallable, can_send: CanSendCallable):
    """Used to disable longitudinal ECUs as needed"""

  @staticmethod
  def deinit(CP: structs.CarParams, can_recv: CanRecvCallable, can_send: CanSendCallable):
    """Used to re-enable longitudinal ECUs as needed"""

  @staticmethod
  def get_steer_feedforward_default(desired_angle, v_ego):
    # Proportional to realigning tire momentum: lateral acceleration.
    return desired_angle * (v_ego**2)

  def get_steer_feedforward_function(self):
    return self.get_steer_feedforward_default

  def torque_from_lateral_accel_linear(self, latcontrol_inputs: LatControlInputs, torque_params: structs.CarParams.LateralTorqueTuning,
                                       lateral_accel_error: float, lateral_accel_deadzone: float, friction_compensation: bool, gravity_adjusted: bool) -> float:
    # The default is a linear relationship between torque and lateral acceleration (accounting for road roll and steering friction)
    friction = get_friction(lateral_accel_error, lateral_accel_deadzone, FRICTION_THRESHOLD, torque_params, friction_compensation)
    return (latcontrol_inputs.lateral_acceleration / float(torque_params.latAccelFactor)) + friction

  def torque_from_lateral_accel(self) -> TorqueFromLateralAccelCallbackType:
    return self.torque_from_lateral_accel_linear

  # returns a set of default params to avoid repetition in car specific params
  @staticmethod
  def get_std_params(candidate: str) -> structs.CarParams:
    ret = structs.CarParams()
    ret.carFingerprint = candidate

    # Car docs fields
    ret.maxLateralAccel = get_torque_params()[candidate]['MAX_LAT_ACCEL_MEASURED']
    ret.autoResumeSng = True  # describes whether car can resume from a stop automatically

    # standard ALC params
    ret.tireStiffnessFactor = 1.0
    ret.steerControlType = structs.CarParams.SteerControlType.torque
    ret.minSteerSpeed = 0.
    ret.wheelSpeedFactor = 1.0

    ret.pcmCruise = True     # openpilot's state is tied to the PCM's cruise state on most cars
    ret.minEnableSpeed = -1. # enable is done by stock ACC, so ignore this
    ret.steerRatioRear = 0.  # no rear steering, at least on the listed cars aboveA
    ret.openpilotLongitudinalControl = False
    ret.stopAccel = -2.0
    ret.stoppingDecelRate = 0.8 # brake_travel/s while trying to stop
    ret.vEgoStopping = 0.5
    ret.vEgoStarting = 0.5
    ret.longitudinalTuning.kf = 1.
    ret.longitudinalTuning.kpBP = [0.]
    ret.longitudinalTuning.kpV = [0.]
    ret.longitudinalTuning.kiBP = [0.]
    ret.longitudinalTuning.kiV = [0.]
    # TODO estimate car specific lag, use .15s for now
    ret.longitudinalActuatorDelay = 0.15
    ret.steerLimitTimer = 1.0
    return ret

  @staticmethod
  def configure_torque_tune(candidate: str, tune: structs.CarParams.LateralTuning, steering_angle_deadzone_deg: float = 0.0, use_steering_angle: bool = True):
    params = get_torque_params()[candidate]

    tune.init('torque')
    tune.torque.useSteeringAngle = use_steering_angle
    tune.torque.kp = 1.0
    tune.torque.kf = 1.0
    tune.torque.ki = 0.1
    tune.torque.friction = params['FRICTION']
    tune.torque.latAccelFactor = params['LAT_ACCEL_FACTOR']
    tune.torque.latAccelOffset = 0.0
    tune.torque.steeringAngleDeadzoneDeg = steering_angle_deadzone_deg

  def update(self, can_packets: list[tuple[int, list[CanData]]]) -> structs.CarState:
    # parse can
    for cp in self.can_parsers.values():
      if cp is not None:
        cp.update(can_packets)

    # get CarState
    ret = self.CS.update(self.can_parsers)

    ret.canValid = all(cp.can_valid for cp in self.can_parsers.values())
    ret.canTimeout = any(cp.bus_timeout for cp in self.can_parsers.values())

    if ret.vEgoCluster == 0.0 and not self.v_ego_cluster_seen:
      ret.vEgoCluster = ret.vEgo
    else:
      self.v_ego_cluster_seen = True

    # Many cars apply hysteresis to the ego dash speed
    ret.vEgoCluster = apply_hysteresis(ret.vEgoCluster, self.CS.out.vEgoCluster, self.CS.cluster_speed_hyst_gap)
    if abs(ret.vEgo) < self.CS.cluster_min_speed:
      ret.vEgoCluster = 0.0

    if ret.cruiseState.speedCluster == 0:
      ret.cruiseState.speedCluster = ret.cruiseState.speed

    ret.buttonEnable = self.CS.update_button_enable(ret.buttonEvents)

    # save for next iteration
    self.CS.out = ret

    return ret


class CarStateBase(ABC):
  def __init__(self, CP: structs.CarParams):
    self.CP = CP
    self.car_fingerprint = CP.carFingerprint
    self.out = structs.CarState()

    self.cruise_buttons = 0
    self.left_blinker_cnt = 0
    self.right_blinker_cnt = 0
    self.steering_pressed_cnt = 0
    self.left_blinker_prev = False
    self.right_blinker_prev = False
    self.cluster_speed_hyst_gap = 0.0
    self.cluster_min_speed = 0.0  # min speed before dropping to 0
    self.secoc_key: bytes = b"00" * 16

    Q = [[0.0, 0.0], [0.0, 100.0]]
    R = 0.3
    A = [[1.0, DT_CTRL], [0.0, 1.0]]
    C = [[1.0, 0.0]]
    x0=[[0.0], [0.0]]
    K = get_kalman_gain(DT_CTRL, np.array(A), np.array(C), np.array(Q), R)
    self.v_ego_kf = KF1D(x0=x0, A=A, C=C[0], K=K)
    self.v_ego_clu_kf = KF1D(x0=x0, A=A, C=C[0], K=K)

    self.softHoldActive = 0
    self.is_metric = True
    self.lkas_enabled = False

    self.modelV2 = None
    self.radarState = None

  @abstractmethod
  def update(self, can_parsers) -> structs.CarState:
    pass

  def update_speed_kf(self, v_ego_raw):
    if abs(v_ego_raw - self.v_ego_kf.x[0][0]) > 2.0:  # Prevent large accelerations when car starts at non zero speed
      self.v_ego_kf.set_x([[v_ego_raw], [0.0]])

    v_ego_x = self.v_ego_kf.update(v_ego_raw)
    return float(v_ego_x[0]), float(v_ego_x[1])
  
  def update_clu_speed_kf(self, v_ego_raw):
    if abs(v_ego_raw - self.v_ego_clu_kf.x[0][0]) > 2.0:  # Prevent large accelerations when car starts at non zero speed
      self.v_ego_clu_kf.set_x([[v_ego_raw], [0.0]])

    v_ego_x = self.v_ego_clu_kf.update(v_ego_raw)
    return float(v_ego_x[0]), float(v_ego_x[1])

  def get_wheel_speeds(self, fl, fr, rl, rr, unit=CV.KPH_TO_MS):
    factor = unit * self.CP.wheelSpeedFactor

    wheelSpeeds = structs.CarState.WheelSpeeds()
    wheelSpeeds.fl = fl * factor
    wheelSpeeds.fr = fr * factor
    wheelSpeeds.rl = rl * factor
    wheelSpeeds.rr = rr * factor
    return wheelSpeeds

  def update_blinker_from_lamp(self, blinker_time: int, left_blinker_lamp: bool, right_blinker_lamp: bool):
    """Update blinkers from lights. Enable output when light was seen within the last `blinker_time`
    iterations"""
    # TODO: Handle case when switching direction. Now both blinkers can be on at the same time
    self.left_blinker_cnt = blinker_time if left_blinker_lamp else max(self.left_blinker_cnt - 1, 0)
    self.right_blinker_cnt = blinker_time if right_blinker_lamp else max(self.right_blinker_cnt - 1, 0)
    return self.left_blinker_cnt > 0, self.right_blinker_cnt > 0

  def update_steering_pressed(self, steering_pressed, steering_pressed_min_count):
    """Applies filtering on steering pressed for noisy driver torque signals."""
    self.steering_pressed_cnt = self.steering_pressed_cnt + 1 if steering_pressed else 0
    self.steering_pressed_cnt = min(self.steering_pressed_cnt, steering_pressed_min_count + 1)
    return self.steering_pressed_cnt > steering_pressed_min_count

  def update_blinker_from_stalk(self, blinker_time: int, left_blinker_stalk: bool, right_blinker_stalk: bool):
    """Update blinkers from stalk position. When stalk is seen the blinker will be on for at least blinker_time,
    or until the stalk is turned off, whichever is longer. If the opposite stalk direction is seen the blinker
    is forced to the other side. On a rising edge of the stalk the timeout is reset."""

    if left_blinker_stalk:
      self.right_blinker_cnt = 0
      if not self.left_blinker_prev:
        self.left_blinker_cnt = blinker_time

    if right_blinker_stalk:
      self.left_blinker_cnt = 0
      if not self.right_blinker_prev:
        self.right_blinker_cnt = blinker_time

    self.left_blinker_cnt = max(self.left_blinker_cnt - 1, 0)
    self.right_blinker_cnt = max(self.right_blinker_cnt - 1, 0)

    self.left_blinker_prev = left_blinker_stalk
    self.right_blinker_prev = right_blinker_stalk

    return bool(left_blinker_stalk or self.left_blinker_cnt > 0), bool(right_blinker_stalk or self.right_blinker_cnt > 0)

  def update_button_enable(self, buttonEvents: list[structs.CarState.ButtonEvent]):
    if not self.CP.pcmCruise:
      for b in buttonEvents:
        # Enable OP long on falling edge of enable buttons
        if b.type in (ButtonType.accelCruise, ButtonType.decelCruise) and not b.pressed:
          return True
    return False

  @staticmethod
  def parse_gear_shifter(gear: str | None) -> structs.CarState.GearShifter:
    if gear is None:
      return GearShifter.unknown
    return GEAR_SHIFTER_MAP.get(gear.upper(), GearShifter.unknown)

  @staticmethod
  def get_can_parsers(CP) -> dict[StrEnum, CANParser]:
    return {}


class CarControllerBase(ABC):
  def __init__(self, dbc_names: dict[StrEnum, str], CP: structs.CarParams):
    self.CP = CP
    self.frame = 0
    self.secoc_key: bytes = b"00" * 16

  @abstractmethod
  def update(self, CC: structs.CarControl, CS: CarStateBase, now_nanos: int) -> tuple[structs.CarControl.Actuators, list[CanData]]:
    pass


INTERFACE_ATTR_FILE = {
  "FINGERPRINTS": "fingerprints",
  "FW_VERSIONS": "fingerprints",
}

# interface-specific helpers

def get_interface_attr(attr: str, combine_brands: bool = False, ignore_none: bool = False) -> dict[str | StrEnum, Any]:
  # read all the folders in opendbc/car and return a dict where:
  # - keys are all the car models or brand names
  # - values are attr values from all car folders
  result = {}
  for car_folder in sorted([x[0] for x in os.walk(BASEDIR)]):
    try:
      brand_name = car_folder.split('/')[-1]
      brand_values = __import__(f'opendbc.car.{brand_name}.{INTERFACE_ATTR_FILE.get(attr, "values")}', fromlist=[attr])
      if hasattr(brand_values, attr) or not ignore_none:
        attr_data = getattr(brand_values, attr, None)
      else:
        continue

      if combine_brands:
        if isinstance(attr_data, dict):
          for f, v in attr_data.items():
            result[f] = v
      else:
        result[brand_name] = attr_data
    except (ImportError, OSError):
      pass

  return result


class NanoFFModel:
  def __init__(self, weights_loc: str, platform: str):
    self.weights_loc = weights_loc
    self.platform = platform
    self.load_weights(platform)

  def load_weights(self, platform: str):
    with open(self.weights_loc) as fob:
      self.weights = {k: np.array(v) for k, v in json.load(fob)[platform].items()}

  def relu(self, x: np.ndarray):
    return np.maximum(0.0, x)

  def forward(self, x: np.ndarray):
    assert x.ndim == 1
    x = (x - self.weights['input_norm_mat'][:, 0]) / (self.weights['input_norm_mat'][:, 1] - self.weights['input_norm_mat'][:, 0])
    x = self.relu(np.dot(x, self.weights['w_1']) + self.weights['b_1'])
    x = self.relu(np.dot(x, self.weights['w_2']) + self.weights['b_2'])
    x = self.relu(np.dot(x, self.weights['w_3']) + self.weights['b_3'])
    x = np.dot(x, self.weights['w_4']) + self.weights['b_4']
    return x

  def predict(self, x: list[float], do_sample: bool = False):
    x = self.forward(np.array(x))
    if do_sample:
      pred = np.random.laplace(x[0], np.exp(x[1]) / self.weights['temperature'])
    else:
      pred = x[0]
    pred = pred * (self.weights['output_norm_mat'][1] - self.weights['output_norm_mat'][0]) + self.weights['output_norm_mat'][0]
    return pred
