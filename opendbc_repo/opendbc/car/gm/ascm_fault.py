"""Malibu ASCM harness on openpilot longitudinal: notice when the ASCM gives up its own picture of the car's motion.

The live ASCM feeds the radar and the front camera on the object bus. In the friend's Malibu (rlogs 0000004a--16 at
56.83 s and 00000042--9 at 49.58 s) it first marked its roll and pitch invalid (0x300) and 10 ms later its path curvature
(0x306) and its speed and yaw rate (0x308). Its own ACC, the camera's outputs and the radar's moving mode all went off with
it, and they stayed off until the car was restarted. openpilot keeps driving on the radar tracks, so nothing else tells
the driver that the stock forward-collision alert and automatic braking are gone.

0x308's LongVelInvalid and YawRateInvalid are GM "...V" validity bits (1 = invalid), placed as in cadillac_ct6_object.dbc
(F_Vehicle_Path_Data_2). In the 83 segments received so far they were set only in that fault, never at ignition on or
in a normal drive, and once set they never cleared within a drive. The cause of the fault is not known.

The speed in the invalid frames stays at what it was when the fault began. In six drives of the same car (2026-12, 253 min)
it began with the car standing, so the radar was told 0 or 0.25 m/s from then on: AscmPathDataWatch.radar_standstill.
"""

ASCM_PATH_INVALID_FRAMES = 100  # 0x308 runs at 50 Hz: 2 s of invalid frames in a row
ASCM_PATH_SPEED_SCALE = 1 / 16  # m/s per count of VehicleSpeed
RADAR_STANDSTILL_SPEED = 0.5  # m/s: 0 and 0.25 in those drives


class AscmPathDataWatch:
  def __init__(self):
    self.invalid_frames = 0
    self.invalid_speed = 0.0  # the highest since the invalid frames began

  def update(self, long_vel_invalid, yaw_rate_invalid, vehicle_speed) -> bool:
    """Feed the 0x308 frames received since the last call; True once ASCM_PATH_INVALID_FRAMES in a row were invalid.
    A valid frame clears it. No frame keeps the last answer."""
    for long_vel, yaw_rate, speed in zip(long_vel_invalid, yaw_rate_invalid, vehicle_speed, strict=True):
      if long_vel or yaw_rate:
        self.invalid_frames = min(self.invalid_frames + 1, ASCM_PATH_INVALID_FRAMES)
        self.invalid_speed = max(self.invalid_speed, float(speed) * ASCM_PATH_SPEED_SCALE)
      else:
        self.invalid_frames = 0
        self.invalid_speed = 0.0
    return self.invalid_frames >= ASCM_PATH_INVALID_FRAMES

  @property
  def radar_standstill(self) -> bool:
    """In the fault, with the radar told all along that the car stands. True while really parked too: the user of it
    (radard) looks at the real speed."""
    return self.invalid_frames >= ASCM_PATH_INVALID_FRAMES and self.invalid_speed < RADAR_STANDSTILL_SPEED
