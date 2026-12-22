"""Brake response alert (user request 2026-12-22): openpilot asks for the friction brake and the car does not slow down.

Traverse 0000032e--038c675381--7 +58 s to --8 +2.4 s (2026-12-22): behind a lead stopped at a red light, 0x315 rose from
50 to 272 counts (about 2.7 m/s^2) over 4 s while the car stayed at 15-17 km/h and slowed by 0.05-0.35 m/s^2. The
commands were valid and the EBCM reported the ACC brake as applying (0x1E9, 0x214, 0x232) with no fault, so nothing
warned; the driver's own braking worked at once. No bus carries the pressure the EBCM builds for ACC braking, so the only
sign is the deceleration itself.

selfdrived raises brakeNoResponse while the brake was at least MIN_BRAKE for the last LAG_S, and for CONFIRM_S less than
FAIL_RATIO of that (the least it was in LAG_S, so the EBCM's own delay and a rising request do not count) shows up in
aEgo. A dip of the request shorter than DIP_S does not count as letting go. A downhill explains the missing part it
causes; an uphill is not counted as braking. It ends as soon as the driver brakes or presses the gas, openpilot stops
controlling or the car stands, or once the car slows as asked (the most in LAG_S) for RECOVER_S or nothing was asked for
LAG_S. Alert only: it changes no command.

Replayed over the 130 segments with a brake request of 312 qlogs (12/20-12/22) and 137 older rlogs, it came up in that
one only, 2.6 s before the driver braked.
"""
import math
from collections import deque

GRAVITY = 9.81
COUNTS_PER_MS2 = 100.0  # GM friction brake counts per m/s^2 of requested deceleration (values.py BRAKE_LOOKUP)
MIN_BRAKE = 60.0
MIN_SPEED = 5 / 3.6     # m/s, to raise it; once on it stays down to standstill
LAG_S = 0.6
CONFIRM_S = 0.3
DIP_S = 0.1
FAIL_RATIO = 0.4
RECOVER_RATIO = 0.6
RECOVER_S = 0.5
MIN_ON_S = 1.0          # unless the driver takes over
MAX_STEP_S = 0.1        # one frame counts for no more than this: a stalled loop is not time the car was seen failing
MAX_GAP_S = 0.5         # a longer gap between usable frames starts over, a shorter one keeps the state
PITCH_DEADZONE = 0.03   # rad: it read -0.024 on the level road of the failure above, which hid the first second of it
MAX_PITCH = 0.15        # rad: a steeper pitch is taken as this (a bad estimate must not explain everything away)


class BrakeResponseAlert:
  def __init__(self):
    self.reset()

  def reset(self):
    self.on = False
    self.on_for = 0.0
    self.failing_for = 0.0      # these count usable frames only: a skipped one proves nothing either way
    self.recovered_for = 0.0
    self.raw = deque()          # (time, brake sent) over DIP_S
    self.sent = deque()         # (time, most sent over DIP_S), from the newest sample at least LAG_S old on
    self.skipped = False

  def update(self, now: float, *, controlling: bool, brake: float, a_ego: float, v_ego: float, standstill: bool,
             pedal_pressed: bool, pitch: float = 0.0, fresh: bool = True) -> bool:
    """One selfdrived frame; True while the alert should be raised. brake: the counts sent (carOutput). pitch: rad,
    uphill positive. fresh: the inputs are current; a frame without them, or with a value that is no number, is skipped."""
    if self.sent and not 0.0 <= now - self.sent[-1][0] <= MAX_GAP_S:
      self.reset()
    if not controlling or pedal_pressed or standstill:
      self.reset()
      return False
    if not fresh or not all(math.isfinite(x) for x in (brake, a_ego, v_ego, pitch)):
      self.skipped = True
      return self.on

    dt = min(now - self.sent[-1][0], MAX_STEP_S) if self.sent and not self.skipped else 0.0
    self.skipped = False
    self.raw.append((now, brake))
    while now - self.raw[0][0] > DIP_S:
      self.raw.popleft()
    self.sent.append((now, max(b for _, b in self.raw)))
    while len(self.sent) > 1 and now - self.sent[1][0] >= LAG_S:
      self.sent.popleft()

    grade = max(min(abs(pitch), MAX_PITCH) - PITCH_DEADZONE, 0.0)
    slope = GRAVITY * (grade if pitch > 0.0 else -grade)
    # what the brakes did: gravity pushing downhill is added back, gravity slowing the car uphill is taken off
    got = (-a_ego - slope) * COUNTS_PER_MS2

    if self.on:
      # against the most asked in LAG_S, not the least: a short drop of the request is not the car answering it
      most = max(b for _, b in self.sent)
      self.on_for += dt
      self.recovered_for = self.recovered_for + dt if got >= RECOVER_RATIO * most else 0.0
      if self.on_for >= MIN_ON_S and (most < MIN_BRAKE / 2 or self.recovered_for >= RECOVER_S):
        self.on = False
        self.failing_for = 0.0
      return self.on

    least = min(b for _, b in self.sent) if now - self.sent[0][0] >= LAG_S else 0.0
    if least < MIN_BRAKE or v_ego < MIN_SPEED or got >= FAIL_RATIO * least:
      self.failing_for = 0.0
      return False
    self.failing_for += dt
    if self.failing_for >= CONFIRM_S:
      self.on, self.on_for, self.recovered_for = True, 0.0, 0.0
    return self.on
