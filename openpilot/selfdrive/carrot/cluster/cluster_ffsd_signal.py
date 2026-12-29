"""The traffic light that the navigation tells of, in the HLV cluster (ClusterHudDisplayMode 5): when it is there, what it says and where it
hangs. Pure logic; cluster_ffsd_draw draws it.

It hangs over the road like a real one, at the top centre. The arrows of the lanes come there before a junction: it moves aside, between them
and the turn on the right. What the driving model takes for a light is not shown (user, 2026-12-30).
"""
from __future__ import annotations

try:
  import cluster_layout2 as L2
  import cluster_layout3 as L3
  from cluster_ffsd_camera import Spring
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_camera import Spring

FADE_S = 0.25
OVER_S = 1.0                 # its seconds are over: so long the next word of it is waited for, for it not to blink
ASIDE_RATE = 7.0             # 1/s: it is there in some 0.8 s
CY = L3.LANES_CY
CENTER_X = L3.DESIGN_W * 0.5
ASIDE_X = 1326.0             # its middle beside the lanes: right of the turn signal's arrow and left of the turn
BOTTOM = CY + L3.SIGNAL_H * 0.5


class NavLight:
  """Call update once a frame."""

  def __init__(self) -> None:
    self.lamp, self.seconds = "", None       # None: not known how long it stays like that
    self.alpha = 0.0
    self.aside = Spring()
    self.last: float | None = None

  def update(self, signal, now: float, lanes: bool, hidden: bool = False) -> None:
    """signal: cluster_models.HudTrafficSignal or None; lanes: whether their arrows are at the top centre; hidden: this is no time for it."""
    dt = 0.0 if self.last is None else min(L3.MAX_DT_S, max(0.0, now - self.last))
    self.last = now
    there = not hidden and signal is not None and signal.lamp in L3.SIGNAL_SLOT and signal.fresh(now)
    if there and signal.seconds > 0:
      since = signal.received_at if signal.counted_at is None else signal.counted_at
      there = now - since < signal.seconds + OVER_S
    if there:
      self.lamp, self.seconds = signal.lamp, signal.remaining(now) if signal.seconds > 0 else None
    before, self.alpha = self.alpha, L2.approach(self.alpha, float(there), dt, FADE_S)
    if before <= 0.0:
      self.aside = Spring(float(lanes))
    else:
      self.aside.to(float(lanes), ASIDE_RATE, dt)

  @property
  def x(self) -> float:
    return CENTER_X + (ASIDE_X - CENTER_X) * self.aside.value

  @property
  def over_road(self) -> float:
    """How much of it is where the road's far end is, 0..1."""
    return self.alpha * (1.0 - max(0.0, min(1.0, self.aside.value)))
