"""Traverse with a comma pedal (gas interceptor) on its SDGM openpilot-long setup: a light accelerator tap out of the
ECM's ACC standstill, so a start after an engaged stop needs no foot (user request 2026-12-13, "자동재출발때 쓸거야").

rlogs 000002ea/000002eb (2026-12-12, seven engaged stops): after the stop the ECM's AcceleratorPedal2 CruiseState stayed
4 (STANDSTILL) and the ECM ignored 0x2CB. LongControl went starting and sent gas 1346 with the friction brake off, yet the
wheels stayed still until the driver pressed the accelerator, 0.5-1.2 s later; the ECM was ACTIVE 0.1 s after that. A
synthesized RES does not reach the ECM through the SDGM (auto_resume.py), so the pedal presses the accelerator instead.

TraversePedalTap (Params, read every 0.5 s) is the press in the ECM's AcceleratorPedal2 steps (254 = the floor), 18 by
default (about 7 %); 0 turns the tap off.

The pedal (BearTech board, re-tuned for the Traverse on 2026-12-13: it now passes both sensors through at the stock
voltages) outputs MAX(command, sensor) per channel. Its channel 2 (0x200/0x201 bytes 2-3) is APP D, the high sensor,
and channel 1 (bytes 0-1) APP E, which its firmware makes D / 2 itself. So the tap commands D a little above the
pedal's own resting D and E = D / 2, the pair a real press makes. The shared create_gas_interceptor_command sends the
same physical value on both through the GM DBC's scales: about 747 counts on E and 375 on D, which lifts E alone
(1.19 V) and leaves D at rest, a sensor disagreement for the ECM (P2138).

Measured with the re-tuned pedal (ECM PID 0x49/0x4A, 0x201, AcceleratorPedal2; car parked, 2026-12-13):
  - resting: D ~566 counts (0.94 V, stock), E ~283, the panda's track average 420-445 (6491 quiet frames)
  - the ECM's AcceleratorPedal2 leaves 0 about 55 D counts above rest, then rises ~0.15 step per D count
  - the driver's presses reached a track average of 525-644 by the time AcceleratorPedal2 first left 0

One tap budget per stop made while engaged, at most TAP_MAX_COMMANDS commands and TAP_MAX_NANOS from the first press
(Codex review 2026-12-13 R1, R2): engaging at a standstill gets none, a start that goes back to stopping and starting
again at the same stop does not get a new one, and once the ECM has left its standstill after a tap that stop is done,
rolling or not. The stop is followed on every controller frame (observe), the press only on the 25 Hz commands (update).
Only with the wheels still and a full, fault-free pedal sensor frame from the last PEDAL_MAX_AGE_NS of command time.
"""
from opendbc.car import crc8_pedal, structs
from opendbc.car.gm.values import AccState, CAR

LongCtrlState = structs.CarControl.Actuators.LongControlState

TAP_DEFAULT = 18
TAP_MAX = 60
TAP_MAX_COMMANDS = 25  # 25 Hz commands: at most 1 s of pressing per stop, then the ECM is left in its standstill
TAP_MAX_NANOS = 1_000_000_000  # and never past 1 s from the first press, should the commands come slower
MOVED_SPEED = 0.5  # m/s: engaged driving faster than this ends a stop; the next engaged stop gets its own tap
PEDAL_MAX_AGE_NS = 250_000_000  # a GAS_SENSOR frame older than this: the pedal is not trusted for a tap
PEDAL_STATE_NO_FAULT = 0  # GAS_SENSOR STATE
PEDAL_SENSOR_LEN = 6  # GAS_SENSOR: a shorter frame has no STATE (it would read as 0)
# The driver's foot: the panda's raw track average (bytes 0-1 + bytes 2-3) / 2 above this. 35 over the quietest resting
# maximum (445) and below every press's average when the ECM first saw it (525+). safety_gm.h GM_SDGM_PEDAL_GAS_THRESHOLD.
GAS_PRESSED_THRESHOLD = 480
REST_ALPHA = 1. / 16  # carstate's resting-D filter, per 100 Hz frame, only while the foot is off
TAP_START_COUNTS = 50  # D counts above rest where the ECM's AcceleratorPedal2 is about to leave 0
TAP_COUNTS_PER_STEP = 6.5  # D counts per AcceleratorPedal2 step (1.608 mV per count, ~0.15 step per count)
TAP_MAX_ABOVE_REST = 450  # never more than this above the resting D (the setting's maximum 60 gives 440)
# A starting request below this waits for the plan (longcontrol.py START_PLAN_MIN_ACCEL 0.1): no tap, RES or gas pulse yet.
# A start itself asks for CP.startAccel, 1.0 or 2.0 (user request 2026-12-24).
START_REQUEST_MIN_ACCEL = 0.5  # m/s^2
PANDA_MAX_D = 1100  # safety_gm.h GM_SDGM_PEDAL_MAX_D: the panda refuses a deeper tap (D, or 2 E)


def supports_traverse_pedal(CP) -> bool:
  return bool(CP.carFingerprint == CAR.CHEVROLET_TRAVERSE and CP.openpilotLongitudinalControl and
              CP.enableGasInterceptorDEPRECATED)


def tap_strength(value, current: int) -> int:
  """The stored TraversePedalTap clipped to 0..TAP_MAX; an unreadable value keeps `current` (a tap turned off stays off)."""
  try:
    return min(max(int(value), 0), TAP_MAX)
  except (TypeError, ValueError, OverflowError):
    return current


def tap_command(rest_d, strength: int) -> tuple[int, int]:
  """The tap's (E, D) pedal command counts for `strength` AcceleratorPedal2 steps over the resting D, or (0, 0)."""
  if strength <= 0 or rest_d is None:
    return 0, 0
  d = min(int(round(rest_d)) + min(TAP_START_COUNTS + round(strength * TAP_COUNTS_PER_STEP), TAP_MAX_ABOVE_REST),
          PANDA_MAX_D)
  return d // 2, d


def create_traverse_pedal_command(raw_e: int, raw_d: int, idx: int):
  """GAS_COMMAND (0x200) with raw counts: bytes 0-1 E, 2-3 D, ENABLE with any press, the 4-bit counter, CRC8 (0xD5).
  A release is all zero but the counter and checksum, as create_gas_interceptor_command(0) sends."""
  enable = raw_d > 0
  dat = bytearray(6)
  if enable:
    dat[0:2] = int(raw_e).to_bytes(2, "big")
    dat[2:4] = int(raw_d).to_bytes(2, "big")
  dat[4] = (0x80 if enable else 0) | (idx & 0xF)
  dat[5] = crc8_pedal(dat[:5])
  return 0x200, bytes(dat), 0


def pedal_healthy(state, sensor_ts_nanos: int, now_nanos: int) -> bool:
  """GAS_SENSOR's last frame reports no fault (carstate gives -1 for a short frame) and is fresh at now_nanos, the
  command time, so a host that stopped receiving CAN does not keep the last frame young."""
  return state == PEDAL_STATE_NO_FAULT and sensor_ts_nanos > 0 and 0 <= now_nanos - sensor_ts_nanos <= PEDAL_MAX_AGE_NS


class TraversePedalTap:
  def __init__(self):
    self.strength = 0  # off until the setting has been read (the controller reads it on its first frame)
    self.commands = 0  # tap commands sent in this stop
    self.first_press_nanos = 0
    self.moved_engaged = False  # engaged and driving since the last stop
    self.stop_ready = False  # this stop was made engaged and has not finished its tap

  def observe(self, CC, CS) -> None:
    """Every controller frame: follows the stop, so a single frame of disengagement or of the ECM leaving its
    standstill between two commands is not missed.

    A start that waits for the plan (START_REQUEST_MIN_ACCEL) only follows a disengagement, whose single frame may never
    reach this controller: it ends the stop's tap in the same way, so nothing is left for a later start of this stop
    (Codex review 2026-12-24 R5)."""
    waiting = CC.actuators.longControlState == LongCtrlState.starting and CC.actuators.accel < START_REQUEST_MIN_ACCEL
    if not CC.longActive or waiting:
      self.moved_engaged = self.stop_ready = False
      self.commands = 0
      return
    if self.commands > 0 and CS.pcm_acc_status != AccState.STANDSTILL:
      self.stop_ready = False  # the ECM left its standstill after the tap, rolling or not: this stop is done
    if CS.out.vEgo > MOVED_SPEED and not CS.out.standstill:
      self.moved_engaged = True
      self.stop_ready = False
    elif CS.out.standstill and self.moved_engaged:  # an engaged stop: one tap budget
      self.moved_engaged = False
      self.stop_ready = True
      self.commands = 0

  def update(self, CC, CS, stopping: bool, manual_hold: bool, start_guard: bool, pedal_ok: bool,
             now_nanos: int) -> int:
    """The tap strength (AcceleratorPedal2 steps, tap_command) for this 25 Hz longitudinal command, or 0. observe() has
    seen this frame.

    Only while LongControl is starting from the ECM's standstill after an engaged stop, with the wheels still and the
    pedal healthy, and never with the driver's gas or brake, the driver's hold, soft hold or the planner's start guard
    (a red light) holding the car."""
    starting = CC.longActive and CC.actuators.longControlState == LongCtrlState.starting
    if (not self.stop_ready or not starting or self.strength <= 0 or self.commands >= TAP_MAX_COMMANDS or
        (self.commands > 0 and now_nanos - self.first_press_nanos >= TAP_MAX_NANOS) or stopping or manual_hold or
        start_guard or not pedal_ok or not CS.out.standstill or CS.pcm_acc_status != AccState.STANDSTILL or
        CS.out.gasPressed or CS.out.brakePressed):
      return 0
    if self.commands == 0:
      self.first_press_nanos = now_nanos
    self.commands += 1
    return self.strength
