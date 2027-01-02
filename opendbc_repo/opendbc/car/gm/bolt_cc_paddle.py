"""Regen paddle for the 2017-21 Bolt No-ACC with a comma pedal (CHEVROLET_BOLT_CC, pedal long, GMSafetyFlags.BOLT_CC_PEDAL).

Before this, the car controller asked for the paddle below -0.3 m/s^2 with a RegenPaddle value of 0x20, which the 4-bit
signal packs as 0, and the panda dropped every 0xBD of this car anyway (GM_CAM_TX_MSGS has none). openpilot could only
slow the car by lifting the pedal.

Ported from StarPilot's 2017-21 Bolt pedal path (firestar5683/StarPilot stable: carcontroller.py's paddle hysteresis,
gmcan.py create_bolt_regen_gear / create_bolt_regen_paddle, values.py bolt_pedal_regen_gear):
- the paddle is spoofed only in L, where a 2017-21 Bolt takes it, and only above 2.68 m/s;
- each command sends PRNDL2 7 with ManualMode 1 while pressed (6, "L", when not) and RegenPaddle 2 (0 when not); the
  panda buffers both and sends them right after the stock frames (safety_gm.h, gm_paddle_spoof_path);
- while enabled, and for two commands after, so the last frames the panda holds are releases;
- never while the driver pulls the real paddle.

When to press is not StarPilot's. Its thresholds (-0.65 to -0.90) are for its own command and for the measured
acceleration; here the command (actuators.accel) is a quarter of the plan's target (longitudinalTuning.kf = 0.25 on this
car), so it never got there: no press in 44 minutes of driving. Lifting the pedal in L already slows this car by about
2 m/s^2 (LIFTED_ACCEL), and the paddle by about 2.2 to 2.7, so the paddle is only for what the lifted pedal does not give:
- the plan (actuators.aTarget) asks for as much as the lifted pedal gives, or more; or
- the pedal has been up for a while and the car still slows by clearly less than asked (downhill, limited regen).
It is let go once little is asked, once openpilot wants the pedal again, or once the lifted pedal is enough and the car
slows by more than asked.
"""
import numpy as np

from opendbc.car import structs
from opendbc.car.gm import gmcan

GearShifter = structs.CarState.GearShifter

# In every 2017-21 Bolt No-ACC fingerprint of fingerprints.py and in no 2022-23 one, and the reverse
BOLT_GEN1_MSGS = (0x3FE, 0x4DB, 0x770)
BOLT_GEN2_MSGS = (0x124, 0x14B, 0x18E)

PADDLE_GEAR_GEN1 = 7    # PRNDL2 while the paddle is pressed on a 2017-21 Bolt (5 on a 2022-23 one)
MIN_SPEED = 2.68        # m/s, StarPilot's floor for the paddle spoof
HANDOFF_COMMANDS = 2    # release commands after disengaging

# m/s^2 with the pedal fully lifted in L, without the paddle: medians of a 2019 Bolt on the road from 10 to 60 km/h
# (-2.0 up to 43 km/h, -1.8 above). Above 60 km/h there was nothing to measure: the last value is an estimate.
SPEED_BP = [0., 8., 14., 25.]
LIFTED_ACCEL = [-2.0, -2.0, -1.8, -1.6]

SHORT_ACCEL = 0.5            # m/s^2 less slowing than asked, with the pedal up, that calls for the paddle
SHORT_MIN_TARGET = -1.0      # not for less than this
SHORT_LIFTED_COMMANDS = 10   # the pedal has to be up this long first: the car follows it by about 0.4 s
SHORT_PRESS_COMMANDS = 12

RELEASE_TARGET = -0.8        # little is asked: let go
RELEASE_MARGIN = 0.4         # the lifted pedal is enough again: asked this much less than it gives...
RELEASE_OVER = 0.3           # ...and slowing by this much more than asked

PRESS_COMMANDS = 5           # 0.2 s
RELEASE_COMMANDS = 8
MIN_ON_COMMANDS = 20
MIN_OFF_COMMANDS = 12


def is_bolt_cc_gen1(fingerprint) -> bool:
  bus0 = fingerprint.get(0, {})
  return any(msg in bus0 for msg in BOLT_GEN1_MSGS) and not any(msg in bus0 for msg in BOLT_GEN2_MSGS)


class BoltCcRegenPaddle:
  """Decides the paddle once per longitudinal command (25 Hz) and builds the frames for the panda to send."""

  def __init__(self):
    self.handoff = 0
    self.reset()

  def reset(self):
    self.pressed = False
    self.press_count = 0
    self.short_count = 0
    self.release_count = 0
    self.lifted_count = 0
    self.min_on = 0
    self.min_off = 0

  def decide(self, a_target: float, a_ego: float, v_ego: float, pedal_lifted: bool) -> bool:
    lifted_accel = np.interp(max(v_ego, 0.), SPEED_BP, LIFTED_ACCEL)
    self.lifted_count = self.lifted_count + 1 if pedal_lifted else 0

    # Never while openpilot still presses the pedal
    beyond_pedal = pedal_lifted and a_target <= lifted_accel
    too_little = self.lifted_count > SHORT_LIFTED_COMMANDS and a_target <= SHORT_MIN_TARGET and \
      a_ego >= a_target + SHORT_ACCEL
    let_go = a_target >= RELEASE_TARGET or not pedal_lifted or \
      (a_target >= lifted_accel + RELEASE_MARGIN and a_ego <= a_target - RELEASE_OVER)

    self.press_count = self.press_count + 1 if beyond_pedal else 0
    self.short_count = self.short_count + 1 if too_little else 0
    self.release_count = self.release_count + 1 if let_go else 0
    self.min_on = max(self.min_on - 1, 0)
    self.min_off = max(self.min_off - 1, 0)

    if self.pressed:
      if self.min_on == 0 and self.release_count >= RELEASE_COMMANDS:
        self.pressed = False
        self.min_off = MIN_OFF_COMMANDS
        self.lifted_count = 0
    elif self.min_off == 0 and (self.press_count >= PRESS_COMMANDS or self.short_count >= SHORT_PRESS_COMMANDS):
      self.pressed = True
      self.min_on = MIN_ON_COMMANDS
    return self.pressed

  def update(self, packer, bus, CP, enabled: bool, long_active: bool, gear, driver_regen: bool, v_ego: float,
             a_ego: float, a_target: float, pedal_lifted: bool) -> tuple[list, bool]:
    """Returns the frames to send this command and whether the paddle is pressed (openpilot then sends no gas).

    a_target is the plan's (actuators.aTarget), not the pedal command; pedal_lifted: openpilot sends no gas now."""
    if enabled:
      self.handoff = HANDOFF_COMMANDS
      feed = True
    else:
      feed = self.handoff > 0
      self.handoff = max(self.handoff - 1, 0)

    in_regen_gear = gear == GearShifter.low
    if long_active and in_regen_gear and not driver_regen:
      self.decide(a_target, a_ego, v_ego, pedal_lifted)
    else:
      self.reset()
    spoof_pressed = self.pressed and v_ego > MIN_SPEED

    frames = []
    if feed and in_regen_gear and not driver_regen:
      frames.append(gmcan.create_prndl2_command(packer, bus, spoof_pressed, CP, paddle_gear=PADDLE_GEAR_GEN1))
      frames.append(gmcan.create_regen_paddle_press_command(packer, bus, spoof_pressed))
    return frames, spoof_pressed
