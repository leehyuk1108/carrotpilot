"""What the first-run guide needs to know about the device (2026-12-21).

  device kind     C4 (mici) or C3 (tici/tizi): the screen guide explains the C4 driving screen only.
  outside monitor a TURZX USB display on the comma, found by its USB ids in sysfs. Reading sysfs never
                  opens the device, so a running HUD (cluster_autorun.py) is not disturbed.

The monitor set the guide writes lives here, the one place that knows it (owner request 2026-12-21:
custom cluster, which became the HLV cluster 2026-12-30, automatic brightness, 20 frames a second).
"""
from __future__ import annotations

import os
from typing import Any, Callable, Dict

USB_DEVICES_ROOT = "/sys/bus/usb/devices"

# cluster/cluster_usb_display.py: TURZX_USB_VENDOR_ID, TURZX_USB_PRODUCT_IDS, HUD_MODE_PRODUCT_IDS.
# Only the 9.2-inch display has a ClusterHud mode (1); the 12.3-inch one is found but cannot be driven.
TURZX_VENDOR = "1cbe"
TURZX_PRODUCTS = {
  "0092": ("TURZX 9.2", True),
  "0123": ("TURZX 12.3", False),
}

CLUSTER_MONITOR_VALUES: Dict[str, int] = {
  "ClusterHud": 1,              # TURZX 9.2
  "ClusterHudDisplayMode": 5,   # HLV cluster
  "ClusterHudBrightness": 0,    # automatic, from the road camera
  "ClusterHudFps": 20,
}


def _read_id(path: str) -> str:
  try:
    with open(path, encoding="ascii", errors="replace") as f:
      return f.read().strip().lower()
  except OSError:
    return ""


def find_cluster_monitor(root: str = USB_DEVICES_ROOT) -> Dict[str, Any]:
  """{"found", "model", "supported"} for the first TURZX display on the USB bus, supported ones first."""
  found = []
  try:
    entries = sorted(os.listdir(root))
  except OSError:
    entries = []
  for entry in entries:
    base = os.path.join(root, entry)
    if _read_id(os.path.join(base, "idVendor")) != TURZX_VENDOR:
      continue
    product = _read_id(os.path.join(base, "idProduct"))
    if product in TURZX_PRODUCTS:
      found.append(TURZX_PRODUCTS[product])
  if not found:
    return {"found": False, "model": "", "supported": False}
  found.sort(key=lambda item: not item[1])
  model, supported = found[0]
  return {"found": True, "model": model, "supported": supported}


def device_kind(get_device_type: Callable[[], str] | None = None) -> str:
  """"c4" for mici, "c3" for tici/tizi, "" when unknown (a PC running the web server)."""
  if get_device_type is None:
    try:
      from openpilot.system.hardware import HARDWARE
      get_device_type = HARDWARE.get_device_type
    except Exception:
      return ""
  try:
    kind = str(get_device_type() or "").lower()
  except Exception:
    return ""
  if kind == "mici":
    return "c4"
  if kind in ("tici", "tizi"):
    return "c3"
  return ""


def intro_hardware(root: str = USB_DEVICES_ROOT, get_device_type: Callable[[], str] | None = None) -> Dict[str, Any]:
  return {"device": device_kind(get_device_type), "monitor": find_cluster_monitor(root)}
