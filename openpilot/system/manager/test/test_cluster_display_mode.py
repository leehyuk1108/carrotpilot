"""A stored ClusterHudDisplayMode 3, the custom cluster, becomes the HLV cluster at a start (user, 2026-12-30)."""
from pathlib import Path

import pytest

from openpilot.system.manager.cluster_display_mode import join_custom_cluster

ROOT = Path(__file__).resolve().parents[3]


class FakeParams:
  def __init__(self, value):
    self.value, self.writes = value, []

  def get(self, key):
    assert key == "ClusterHudDisplayMode"
    return self.value

  def put_int(self, key, value):
    self.writes.append((key, value))
    self.value = value


@pytest.mark.parametrize("stored", [None, 0, 1, 2, 4, 5, 6])
def test_every_other_mode_stays(stored):
  params = FakeParams(stored)
  assert not join_custom_cluster(params) and params.writes == []


def test_the_custom_cluster_becomes_the_hlv_cluster_once():
  params = FakeParams(3)
  assert join_custom_cluster(params) and params.writes == [("ClusterHudDisplayMode", 5)]
  assert not join_custom_cluster(params) and len(params.writes) == 1


def test_it_runs_at_a_start_after_the_defaults_and_cannot_stop_it():
  source = (ROOT / "system/manager/manager.py").read_text(encoding="utf-8")
  init = source[source.index("def manager_init"):source.index("def manager_cleanup")]
  call = init.index("join_custom_cluster(params)")
  assert init.index("clear_old_gm_steer_delta(params)") < call
  assert init[:call].rstrip().endswith("import join_custom_cluster") and "except Exception:" in init[call:call + 80]
