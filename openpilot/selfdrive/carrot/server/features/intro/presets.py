"""Carrot intro driving-control presets.

This module is the ONLY place the preset values live. The browser sends a
preset name; the server decides what that means.

Why not let the client write them?
  There is no bulk param write API, so the client would have to call
  POST /api/param_set once per param. A failure partway through leaves the
  vehicle control settings half-applied — the browser would have set, say,
  HyundaiCameraSCC but not SpeedFromPCM. These are driving control params;
  a partial state is not acceptable. Applying them here keeps it one request.

Preset table (confirmed 2026-07-17):

                        HyundaiCameraSCC  SpeedFromPCM  EnableCornerRadar  AutoCruiseControl
  radar_long   (ADAS)          1               0               1                  1
  camera_long  (camera)        1               0               0                  1
  stock        (stock SCC)     0               2               0                  0

  DriverMonitoringMode / EnableRadarTracks are 0 for all three; AutoEngage is 2 for all three.

EnableCornerRadar is the ONLY axis separating radar_long from camera_long.
Changing it makes the two presets identical — do not "tidy" it away.

CanfdHDA2 is NOT part of a preset. It comes from the HDA step and is only
written for Hyundai/Kia/Genesis; other brands keep whatever they had.

The presets themselves are Hyundai/Kia/Genesis only too (2026-12-18). The
question is where a Hyundai harness sits, and the values are not neutral on
other brands: on a GM car AutoEngage 2 turns on the auto resume and the cruise
main switch (gm/auto_resume.py, gm/carstate.py), AutoCruiseControl 1 the auto
cruise engage (gm/carcontroller.py) and SpeedFromPCM 2 the set speed shown
(car/cruise.py). The intro skips the step for other cars and the server
refuses a preset once the car is known to be another brand.
"""
from __future__ import annotations

from typing import Dict

# Param -> value. Keys must exist in selfdrive/carrot_settings.json so the
# clamp in services.params can validate them.
PRESETS: Dict[str, Dict[str, int]] = {
  "radar_long": {
    "HyundaiCameraSCC": 1,   # 1: long-con vehicle (interface.py forces OP long)
    "SpeedFromPCM": 0,       # 0: curve/camera decel + long
    "DriverMonitoringMode": 0,          # driver monitoring stays ON
    "EnableRadarTracks": 0,  # 0: use SCC radar
    "EnableCornerRadar": 1,  # harness is on ADAS/radar, so corner radar is reachable
    "AutoCruiseControl": 1,
    "AutoEngage": 2,         # 2: steering ON + cruise standby
  },
  "camera_long": {
    "HyundaiCameraSCC": 1,
    "SpeedFromPCM": 0,
    "DriverMonitoringMode": 0,
    "EnableRadarTracks": 0,
    "EnableCornerRadar": 0,  # harness is on the camera only
    "AutoCruiseControl": 1,
    "AutoEngage": 2,
  },
  "stock": {
    "HyundaiCameraSCC": 0,   # 0: no CAMERA_SCC flag -> stock SCC keeps longitudinal
    "SpeedFromPCM": 2,       # 2: curve/camera decel only (button spam)
    "DriverMonitoringMode": 0,
    "EnableRadarTracks": 0,
    "EnableCornerRadar": 0,
    "AutoCruiseControl": 0,
    "AutoEngage": 2,
  },
}

PRESET_NAMES = tuple(PRESETS.keys())

# Set from the HDA step, not from a preset. Hyundai/Kia/Genesis only.
HDA_PARAM = "CanfdHDA2"

# /api/cars maker keys (first word of the car_docs name) that take the presets.
# opendbc files all three under brand "hyundai".
HKG_MAKERS = ("Hyundai", "Kia", "Genesis")
# CarSelected3's params_keys.h default: no car chosen.
NO_SELECTED_CAR = ("", "MOCK")


def preset_allowed_for(selected_car: str | None, brand: str | None) -> bool:
  """Whether a preset may be applied to this car.

  selected_car is CarSelected3 (the car_docs name the intro or the car picker
  wrote, e.g. "Hyundai Sonata 2020"); it decides, because it forces the
  fingerprint at the next start. Without one, brand is the last start's
  CarParams brand. With neither the car is unknown and the old behaviour stays.
  """
  car = str(selected_car or "").strip()
  if car and car.upper() not in NO_SELECTED_CAR:
    return car.split()[0] in HKG_MAKERS
  if brand:
    return str(brand) == "hyundai"
  return True


def get_preset(name: str) -> Dict[str, int] | None:
  """Return a copy of the preset, or None when the name is unknown."""
  values = PRESETS.get(str(name or "").strip())
  return dict(values) if values else None
