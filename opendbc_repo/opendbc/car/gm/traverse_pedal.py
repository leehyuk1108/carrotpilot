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

Since 2026-12-25 the brake leaves first and the car rolls on its own creep (controls/lib/creep_start.py); the tap comes with
the gas after it, so usually on turning wheels and also in LongControl's pid. The driver's own presses had taken the ECM out
of its standstill that way within 0.15 s, at 2.7 and 5.1 km/h (0000034e 14:25:57 and 14:22:02).

One tap budget, at most TAP_MAX_COMMANDS commands and TAP_MAX_NANOS of pressing, per stop of the car, however often it is
engaged there (Codex reviews 2026-12-13 R1, R2 and 2026-12-25 R2). Until 2026-12-25 engaging at a standstill got none ("the
driver starts it"): the user pressed RES while standing, the lead left and the car only crept, 2.7 km/h after 3 s (0000034e
14:21:54, 14:25:54), while the six starts with a tap that day woke the ECM within 0.17 s. Such an engagement gets its tap once
the ECM has been in its standstill for TAP_ENGAGE_WAIT_FRAMES. A start that goes back to stopping and starting again at the
same stop does not get a new budget, one after MOVED_DISTANCE does, and once the ECM has left its standstill after a tap that engagement is done, rolling or
not. The stop is followed on every controller frame (observe), the press only on the 25 Hz commands (update). Only after a
stop the wheels have shown, below TAP_MAX_SPEED and with a full, fault-free pedal sensor frame from the last
PEDAL_MAX_AGE_NS of command time.
"""
from opendbc.car import DT_CTRL, crc8_pedal, structs
from opendbc.car.gm.values import AccState, CAR

LongCtrlState = structs.CarControl.Actuators.LongControlState

TAP_DEFAULT = 18
TAP_MAX = 60
TAP_MAX_COMMANDS = 25  # 25 Hz commands: at most 1 s of pressing per stop, then the ECM is left in its standstill
TAP_MAX_NANOS = 1_000_000_000  # and no press after 1 s of it, should the commands come slower
MOVED_SPEED = 0.5  # m/s: driving faster than this ends a stop; the next one gets its own tap
MOVED_DISTANCE = 0.5  # m: and so does this far on turning wheels, however slowly
TAP_MAX_SPEED = 3.0  # m/s: the creep of a start whose brake has left (creep_start.py) stays well below
TAP_ENGAGE_WAIT_FRAMES = 100  # 1 s in the ECM's standstill after engaging there, before the first press
TAP_REQUEST_MIN_ACCEL = 0.25  # m/s^2: a request for gas. The creep asks for 0, the gas after it starts at 0.5
# pid may stay between the two behind a lead that drives off slowly, and the ECM ignores that as well: a second above this is a
# request too. A start that waits for its plan asks for a Float32 0.1 at most.
TAP_WEAK_MIN_ACCEL = 0.1 + 1e-6  # m/s^2
TAP_WEAK_COMMANDS = 25
PEDAL_MAX_AGE_NS = 250_000_000  # a GAS_SENSOR frame older than this: the pedal is not trusted for a tap
PEDAL_STATE_NO_FAULT = 0  # GAS_SENSOR STATE
PEDAL_SENSOR_LEN = 6  # GAS_SENSOR: a shorter frame has no STATE (it would read as 0)
# The driver's foot: the panda's raw track average (bytes 0-1 + bytes 2-3) / 2 above this. 35 over the quietest resting
# maximum (445) and below every press's average when the ECM first saw it (525+). safety_gm.h GM_SDGM_PEDAL_GAS_THRESHOLD.
GAS_PRESSED_THRESHOLD = 480
REST_AVERAGE = 425  # the same average with the foot off
REST_ALPHA = 1. / 16  # carstate's resting-D filter, per 100 Hz frame, only while the foot is off
TAP_START_COUNTS = 50  # D counts above rest where the ECM's AcceleratorPedal2 is about to leave 0
TAP_COUNTS_PER_STEP = 6.5  # D counts per AcceleratorPedal2 step (1.608 mV per count, ~0.15 step per count)
TAP_MAX_ABOVE_REST = 450  # never more than this above the resting D (the setting's maximum 60 gives 440)
# A starting request below this waits for the plan (longcontrol.py START_PLAN_MIN_ACCEL 0.1) or creeps (creep_start.py): no
# gas pulse yet. The gas after the creep starts here, a start without one asks for CP.startAccel, 1.0 or 2.0.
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
    self.spent_nanos = 0  # pressed in this stop, each press up to the next command
    self.press_nanos = None  # when the last command pressed, or None
    self.pressed = False  # in this engagement
    self.stood = False  # the wheels have stood still, and the car has not driven since
    self.moved = False  # driven since the last stop
    self.travel = 0.0  # m since the wheels stood
    self.done = False  # the ECM has left its standstill after this engagement's tap
    self.wait_frames = TAP_ENGAGE_WAIT_FRAMES  # controller frames in the ECM's standstill still to wait after engaging
    self.weak_commands = 0  # commands with a request over TAP_WEAK_MIN_ACCEL, less those under it since

  def observe(self, CC, CS) -> None:
    """Every controller frame: follows the stop, so a single frame of disengagement or of the ECM leaving its
    standstill between two commands is not missed."""
    standing_by = CS.pcm_acc_status == AccState.STANDSTILL
    if CS.out.standstill:
      self.stood = True
      if self.moved:  # the next stop, engaged or not: its own budget
        self.moved = self.done = self.pressed = False
        self.commands = self.spent_nanos = 0
      self.travel = 0.0
    else:
      self.travel += abs(CS.out.vEgo) * DT_CTRL
      self.moved = self.moved or CS.out.vEgo > MOVED_SPEED or self.travel >= MOVED_DISTANCE
      if CS.out.vEgo > MOVED_SPEED and not standing_by:
        self.stood = False  # driving, not the creep out of a stop
    if not CC.longActive:
      self.pressed = self.done = False
      self.wait_frames = TAP_ENGAGE_WAIT_FRAMES
      return
    if not standing_by:
      if self.pressed:
        self.done = True  # the ECM left its standstill after the tap, rolling or not
      if CS.out.vEgo > MOVED_SPEED:
        self.wait_frames = 0  # engaged driving: the next stop is an engaged one
    elif self.wait_frames > 0:
      self.wait_frames -= 1

  def _asks_for_gas(self, CC) -> bool:
    asks = CC.longActive and CC.actuators.longControlState in (LongCtrlState.starting, LongCtrlState.pid)
    if not asks:
      self.weak_commands = 0
      return False
    if CC.actuators.accel <= TAP_WEAK_MIN_ACCEL:  # a creep or a brake: the press would replace it (Codex 2026-12-25 Q1)
      self.weak_commands = max(self.weak_commands - 1, 0)
      return False
    self.weak_commands += 1
    return CC.actuators.accel >= TAP_REQUEST_MIN_ACCEL or self.weak_commands >= TAP_WEAK_COMMANDS

  def update(self, CC, CS, stopping: bool, manual_hold: bool, start_guard: bool, pedal_ok: bool,
             now_nanos: int) -> int:
    """The tap strength (AcceleratorPedal2 steps, tap_command) for this 25 Hz longitudinal command, or 0. observe() has
    seen this frame.

    Only while LongControl asks for gas (starting or pid) in the ECM's standstill, at walking pace and with the pedal
    healthy, and never with the driver's gas or brake, the driver's hold, soft hold or the planner's start guard (a red
    light) holding the car, or while the newest plan slows down (start_guard too)."""
    if self.press_nanos is not None:
      self.spent_nanos += now_nanos - self.press_nanos
      self.press_nanos = None
    if (not self._asks_for_gas(CC) or not self.stood or self.done or self.wait_frames > 0 or self.strength <= 0 or
        self.commands >= TAP_MAX_COMMANDS or self.spent_nanos >= TAP_MAX_NANOS or stopping or manual_hold or start_guard or
        not pedal_ok or abs(CS.out.vEgo) > TAP_MAX_SPEED or CS.pcm_acc_status != AccState.STANDSTILL or
        CS.out.gasPressed or CS.out.brakePressed):
      return 0
    self.press_nanos = now_nanos
    self.pressed = True
    self.commands += 1
    return self.strength
