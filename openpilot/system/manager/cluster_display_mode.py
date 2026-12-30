"""The external HUD's custom cluster (ClusterHudDisplayMode 3) became one with the HLV cluster (5) on 2026-12-30. The HUD takes a 3
for a 5 by itself (cluster_config.normalize_cluster_display_mode); the stored one is changed here at a start, for the settings to
say what is shown."""

PARAM = "ClusterHudDisplayMode"
CUSTOM, HLV = 3, 5


def join_custom_cluster(params) -> bool:
  """Whether there was one to change."""
  if params.get(PARAM) != CUSTOM:
    return False
  params.put_int(PARAM, HLV)
  return True
