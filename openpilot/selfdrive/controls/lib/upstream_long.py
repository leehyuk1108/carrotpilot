"""Which cars run upstream carrotpilot's longitudinal behavior instead of this fork's.

Owner's decision, 2026-12-29: Hyundai, Kia and Genesis follow the latest upstream (ajouatom carrot-wip), while GM keeps
what was tuned and measured on the Traverse and the Bolt. Every shared file asks this one question, so that a difference
between the two is found by searching for this name.
"""


def uses_upstream_long(CP) -> bool:
  return getattr(CP, "brand", "") == "hyundai"


def control_y_rel(lead) -> float:
  """A lead's lateral position as upstream's rules know it. This fork gives an SCC lead its measured yRel for the
  screens; radard marks it by leaving dPath and vLat at exactly 0, and upstream publishes 0 there."""
  if getattr(lead, "dPath", None) == 0.0 and getattr(lead, "vLat", None) == 0.0:
    return 0.0
  return lead.yRel
