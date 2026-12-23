"""The Traverse's rear parking sensors, for the HUD while reversing.

The parking module (0xBB) puts them only on the low-speed CAN (0x103A80BB, about every 0.1 s while a value changes and
only in R), which the comma hears through the Carrot-B1 board. b1_remote writes the frame's bytes to REAR_PARK_PATH
while the car is in R and board data keeps coming, stamped with time.monotonic. A file not rewritten for
REAR_PARK_MAX_AGE_S (board gone, b1_alerts stopped) counts as no reading: a distance that stopped moving must never
stay on the screen.
"""
from __future__ import annotations

import json
import os
import time

try:
  from cluster_models import HudRearPark
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.cluster_models import HudRearPark

REAR_PARK_PATH = "/dev/shm/b1-rear.json"
REAR_PARK_MAX_AGE_S = 1.0
REAR_PARK_READ_S = 0.05
NO_OBJECT = 0xFFF


def decode_rear_park(data: bytes) -> HudRearPark | None:
  """Park_Assistant_Rear_Status: 2 bits of state (1 = on), 12 bits of the nearest object's distance in cm, then four
  zones' levels, 1 (nearest) to 4, 0 for nothing there. None when the sensors are off."""
  if len(data) != 4 or data[0] >> 4 & 3 != 1:
    return None
  raw = (data[0] & 0xF) << 8 | data[1]
  zones = tuple(z if 1 <= z <= 4 else 0 for z in (data[2] & 0xF, data[2] >> 4, data[3] & 0xF, data[3] >> 4))
  return HudRearPark(None if raw == NO_OBJECT else raw / 100.0, zones)


class RearParkReader:
  def __init__(self, path: str = REAR_PARK_PATH, mono=time.monotonic) -> None:
    self.path, self.mono = path, mono
    self.next_read = 0.0
    self.mtime_ns: int | None = None
    self.stamp = -1e9
    self.value: HudRearPark | None = None

  def read(self) -> HudRearPark | None:
    now = self.mono()
    if now >= self.next_read:
      self.next_read = now + REAR_PARK_READ_S
      try:
        mtime_ns = os.stat(self.path).st_mtime_ns
        if mtime_ns != self.mtime_ns:
          self.mtime_ns = mtime_ns
          with open(self.path) as f:
            status = json.load(f)
          self.value, self.stamp = decode_rear_park(bytes.fromhex(status["data"])), float(status["mono"])
      except (OSError, ValueError, TypeError, KeyError):
        self.mtime_ns, self.value, self.stamp = None, None, -1e9
    return self.value if 0.0 <= now - self.stamp <= REAR_PARK_MAX_AGE_S else None
