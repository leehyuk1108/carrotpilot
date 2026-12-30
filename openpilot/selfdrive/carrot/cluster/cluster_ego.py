"""Display-only vehicle selection and Bolt lamps. Keep in sync with pretty_ego.js."""
from __future__ import annotations

from typing import Any


def ego_model(fingerprint: str) -> str:
  if fingerprint == "CHEVROLET_TRAVERSE":
    return "traverse"
  # Bolt EV and EUV deliberately share this sprite, including non-ACC and pedal variants.
  if fingerprint.startswith("CHEVROLET_BOLT_") or fingerprint == "CHEVROLET_BOLT":
    return "bolt"
  if fingerprint == "HYUNDAI_ELANTRA":      # the AD of 2015 to 2019. Only HLV mode has a model of it: elsewhere it is drawn as any other car
    return "elantra"
  return "generic"


def bolt_lamps(data: bytes, age: float) -> dict[str, Any]:
  """Fresh four-byte Bolt BCM 0x140, bus 0 only. The 1 Hz frame also arrives on changes.
  Brake bit 6 includes braking without pedal input. Bits 1/4 match the parking/low-beam
  pattern in the Bolt logs, bit 7 is DBC HighBeamsActive. No use for vehicle control.
  """
  if len(data) != 4 or not -0.15 <= age <= 3.0:
    return {}
  lights = data[0]
  return {"brake_lights": bool(lights & 0x40), "hazard_lights": bool(data[2] & 0x80),
          "exterior_lamps": 3 if lights & 0x80 else 2 if lights & 0x10 else 1 if lights & 2 else 0}
