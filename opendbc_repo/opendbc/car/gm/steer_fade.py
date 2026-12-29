"""LKA torque that is back at zero when slowing down ends the steering (Bolt without ACC)."""
import numpy as np


class LowSpeedSteerFade:
  """Largest LKA torque the EPS can still take back before the car is down at the minimum steer speed.

  The Bolt's EPS moves its torque by only 0.35 Nm per 0.1 s (a Malibu's fell by 1.3), so steering that ends with torque
  left keeps pushing for up to 0.7 s with the status already inactive: 19 of 21 times in the logs of two Bolt EVs. The
  stock camera was back at zero torque before it ended LKA all 6 times it was seen (other GM cars). Both Bolt EVs
  latched a permanent LKA fault, 9 and 15 s after steering that ended with torque left (logs #100 and #124, 2026-12).
  That this is the cause is not proven: most such ends had no fault.

  The limit follows the speed and the deceleration alone, every control frame, so it does not depend on which frames
  send a command. A deceleration counts at once and fades with DECEL_RELEASE: slowly near the minimum, where one that
  comes and goes would let the torque back in just before the end, and fast above, so that a car that braked hard to
  turn at 15 km/h steers right away.
  A car that speeds up is not limited. 3 Nm take the EPS 0.86 s, so a car already close to the minimum when it starts
  to brake hard, or brakes again after letting go for 0.5 s, still ends with some left (15 to 12 km/h at 2 m/s^2:
  1.9 of 3 Nm); the torque then falls as fast as it can."""
  EPS_RATE = 350.       # 0x180 counts per s the EPS follows: 0.35 Nm per 0.1 s, 100 counts per Nm
  MARGIN = 0.2          # s, for the lag of aEgo and of the command
  DECEL_GAIN = 1.25     # braking that still builds up
  DECEL_MIN = 0.05      # m/s^2, assumed at a steady speed: full torque from 0.2 km/h above the minimum
  DECEL_RELEASE = [0.6, 0.2]        # s, time constant
  DECEL_RELEASE_SPEED = [0.4, 0.8]  # m/s above the minimum (13.4 and 14.9 km/h)

  def __init__(self, min_steer_speed: float, dt: float):
    self.min_steer_speed = min_steer_speed
    self.dt = dt
    self.decel = 0.
    self.allowed = float("inf")

  def update(self, v_ego: float, a_ego: float) -> None:
    """Every control frame, also while not steering."""
    decel = self.DECEL_MIN - a_ego * (self.DECEL_GAIN if a_ego < 0. else 1.)
    speed_left = max(0., v_ego - self.min_steer_speed)
    release = float(np.interp(speed_left, self.DECEL_RELEASE_SPEED, self.DECEL_RELEASE))
    self.decel = max(0., self.decel * (1. - self.dt / release), decel)
    if self.decel <= 0.:
      self.allowed = float("inf")
    else:
      self.allowed = max(0., speed_left / self.decel - self.MARGIN) * self.EPS_RATE
