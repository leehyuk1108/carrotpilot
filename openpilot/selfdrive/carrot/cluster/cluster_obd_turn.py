"""The turn lamps the OBD dongle flashes (obd_control's turn-signal hold), for the HUD's turn signals.

obd_control drives the Traverse's turn lamps itself over Bluetooth (BCM CPID 02) to keep a lane change signalled after
the lever is let go. Those flashes never reach carState (the BCM's own turn-signal state, 0x140, stays off), so the HUD
reads them from obd_control's status file: the side it flashes ("turn") and whether it has the lamps lit this moment
("flash", told just before the request goes out). "beat" is when the lamps of this flash, or the next one, go on: the
Carrot-B1 board keeps the car's own cluster on that rhythm by itself (b1_alerts). The file is written atomically on every change, stamped with time.monotonic ("mono", one clock for every
process on the device), so a flashing side rewrites it each edge; one not rewritten for OBD_STATUS_MAX_AGE_S
(obd_control stopped, the file left from before) counts as no flash.
"""
from __future__ import annotations

import json
import os
import time
from dataclasses import replace

OBD_STATUS_PATH = "/dev/shm/obd-control.json"
OBD_STATUS_MAX_AGE_S = 2.0    # a flash edge goes out every 0.35-0.4 s; a request waits up to 1 s for its answer
OBD_FLASH_ON_S = 0.4          # obd_control's BLINK_ON_S
OBD_EDGE_LATE_S = 0.35        # an edge this late: the lamps have left their rhythm (a request waits for its answer)
OBD_STATUS_READ_S = 0.05      # the HUD draws ~10-30 frames a second: stat the file at most this often


class ObdTurnReader:
  def __init__(self, path: str = OBD_STATUS_PATH, mono=time.monotonic, sides: tuple[str, ...] = ("left", "right"),
               read_s: float = OBD_STATUS_READ_S) -> None:
    self.path, self.mono, self.sides = path, mono, sides   # b1_alerts also follows "hazard" (the web hazard button)
    self.read_s = read_s                                    # ... and looks as often as it asks
    self.next_read = 0.0
    self.mtime_ns: int | None = None
    self.side: str | None = None
    self.lit = self.soon = False
    self.stamp = -1e9
    self.armed = False   # the dongle takes the driver's signal over any moment (obd_control's "armed")
    self.take: str | None = None     # ... and is ready to: the side
    self.beat: float | None = None   # when the lamps go on (time.monotonic), while they keep their rhythm
    self.told: tuple[str | None, float | None] = (None, None)
    self.value: tuple[str | None, bool] = (None, False)

  def read(self) -> tuple[str | None, bool]:
    """(side the dongle flashes or None, lit now)."""
    now = self.mono()
    if now < self.next_read:
      return self.value
    self.next_read = now + self.read_s
    try:
      mtime_ns = os.stat(self.path).st_mtime_ns
    except OSError:
      self.mtime_ns, self.value, self.armed, self.take, self.beat = None, (None, False), False, None, None
      return self.value
    if mtime_ns != self.mtime_ns:
      self.mtime_ns = mtime_ns
      try:
        with open(self.path) as f:
          status = json.load(f)
        side = status.get("turn")
        self.side = side if side in self.sides else None
        self.lit = bool(status.get("flash"))
        self.soon = status.get("armed") in self.sides
        beat = status.get("beat")
        self.told = (status["armed"] if self.soon and status.get("take") else None, None if beat is None else float(beat))
        self.stamp = float(status["mono"])
      except (OSError, ValueError, TypeError, AttributeError, KeyError):
        self.side, self.lit, self.soon, self.told, self.stamp = None, False, False, (None, None), -1e9
    fresh = 0.0 <= now - self.stamp <= OBD_STATUS_MAX_AGE_S
    self.armed = fresh and self.soon
    self.take = self.told[0] if fresh else None
    self.value = (self.side, self.lit) if fresh and self.side is not None else (None, False)
    beat = self.told[1] if self.value[0] else None
    self.beat = beat if beat is not None and now <= beat + (OBD_FLASH_ON_S if self.lit else 0.0) + OBD_EDGE_LATE_S else None
    return self.value


def with_obd_turn(state, side: str | None, lit: bool):
  """The state with the dongle's flashing side folded into the turn signals (every layout shows it as a signal on)
  and its lamp phase in obd_turn / obd_turn_lit (TurnFlasher draws that side lit exactly then)."""
  if side is None:
    return state if state.obd_turn is None and not state.obd_turn_lit else replace(state, obd_turn=None, obd_turn_lit=False)
  return replace(state, obd_turn=side, obd_turn_lit=lit,
                 left_signal=state.left_signal or side == "left", right_signal=state.right_signal or side == "right")
