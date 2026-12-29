"""Run radar lead tests under both sets of rules (controls/lib/upstream_long.py): this fork's own, which GM and the
other brands keep, and upstream's, which Hyundai, Kia and Genesis use."""
import pytest

from openpilot.selfdrive.carrot.radar_motion.controller import DPathRadarController
from openpilot.selfdrive.carrot.radar_motion.primary import VisionRadarMatcher
from openpilot.selfdrive.carrot.radar_motion.trajectory_cutin import TrajectoryCutInDetector


def lead_rules_fixture(*, upstream_only=(), ours_only=()):
  """An autouse fixture for a test module; the named tests describe a rule that only one of the two sets has."""
  @pytest.fixture(autouse=True, params=["ours", "upstream"])
  def lead_rules(request, monkeypatch):
    name = request.function.__name__
    if name in (upstream_only if request.param == "ours" else ours_only):
      pytest.skip(f"not a rule of {request.param}")
    if request.param == "upstream":
      for cls, flag in ((DPathRadarController, "upstream_lead"), (VisionRadarMatcher, "upstream_lead"),
                        (TrajectoryCutInDetector, "radar_pair_entry")):
        monkeypatch.setattr(cls, "__init__", with_default(cls.__init__, flag))
  return lead_rules


def with_default(init, flag):
  def wrapped(self, *args, **kwargs):
    kwargs.setdefault(flag, True)
    init(self, *args, **kwargs)
  return wrapped
