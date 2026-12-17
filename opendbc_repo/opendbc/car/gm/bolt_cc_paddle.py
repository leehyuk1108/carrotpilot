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
StarPilot's press and release also look at the measured acceleration and have extra stop and hold rules; only its
commanded-acceleration hysteresis is ported here.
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

SPEED_BP = [0., 4., 12., 25.]
PRESS_ACCEL = [-0.90, -0.82, -0.72, -0.65]
RELEASE_ACCEL = [-0.10, -0.17, -0.24, -0.30]
PRESS_COMMANDS = [8., 6., 5., 4.]
RELEASE_COMMANDS = [18., 15., 12., 10.]
MIN_ON_COMMANDS = [34., 27., 20., 16.]
MIN_OFF_COMMANDS = [16., 14., 12., 10.]
# StarPilot's extra press commands in the mid speeds
BOOST_BP = [0., 6., 8., 20., 25.]
BOOST_V = [0., 0., 3., 3., 0.]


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
    self.release_count = 0
    self.min_on = 0
    self.min_off = 0

  def decide(self, accel: float, v_ego: float) -> bool:
    speed = max(v_ego, 0.)
    press_accel = np.interp(speed, SPEED_BP, PRESS_ACCEL)
    release_accel = np.interp(speed, SPEED_BP, RELEASE_ACCEL)
    press_commands = int(round(np.interp(speed, SPEED_BP, PRESS_COMMANDS) + np.interp(speed, BOOST_BP, BOOST_V)))
    release_commands = int(round(np.interp(speed, SPEED_BP, RELEASE_COMMANDS)))

    self.press_count = self.press_count + 1 if accel <= press_accel else max(self.press_count - 1, 0)
    self.release_count = self.release_count + 1 if accel >= release_accel else max(self.release_count - 1, 0)
    self.min_on = max(self.min_on - 1, 0)
    self.min_off = max(self.min_off - 1, 0)

    if self.pressed:
      if self.min_on == 0 and self.release_count >= release_commands:
        self.pressed = False
        self.min_off = int(round(np.interp(speed, SPEED_BP, MIN_OFF_COMMANDS)))
        self.release_count = 0
    elif self.min_off == 0 and self.press_count >= press_commands:
      self.pressed = True
      self.min_on = int(round(np.interp(speed, SPEED_BP, MIN_ON_COMMANDS)))
      self.press_count = 0
    return self.pressed

  def update(self, packer, bus, CP, enabled: bool, long_active: bool, gear, driver_regen: bool, v_ego: float,
             accel: float) -> tuple[list, bool]:
    """Returns the frames to send this command and whether the paddle is pressed (openpilot then sends no gas)."""
    if enabled:
      self.handoff = HANDOFF_COMMANDS
      feed = True
    else:
      feed = self.handoff > 0
      self.handoff = max(self.handoff - 1, 0)

    in_regen_gear = gear == GearShifter.low
    if long_active and in_regen_gear and not driver_regen:
      self.decide(accel, v_ego)
    else:
      self.reset()
    spoof_pressed = self.pressed and v_ego > MIN_SPEED

    frames = []
    if feed and in_regen_gear and not driver_regen:
      frames.append(gmcan.create_prndl2_command(packer, bus, spoof_pressed, CP, paddle_gear=PADDLE_GEAR_GEN1))
      frames.append(gmcan.create_regen_paddle_press_command(packer, bus, spoof_pressed))
    return frames, spoof_pressed
