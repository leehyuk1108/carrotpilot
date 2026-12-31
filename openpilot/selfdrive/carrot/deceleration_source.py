import math


EXTERNAL_NAVI_SOURCES = frozenset((
  "cam", "section", "bump", "police", "waze", "road", "atc", "atc2", "route",
))
VEHICLE_NAVI_SOURCES = frozenset(("hda", "hda_section", "hda_bump", "hda_curve", "school"))

DECELERATION_SOURCE_LABELS = {
  "cam": "cam",
  "section": "section",
  "bump": "bump",
  "police": "police",
  "waze": "waze",
  "road": "road",
  "atc": "turn",
  "atc2": "turn",
  "route": "route",
  "hda": "cam",
  "hda_section": "section",
  "hda_bump": "bump",
  "hda_curve": "route",
  "school": "school",
  "gas": "gas",
  "vturn": "vturn",
  "model": "model",
  "turn": "turn",
}


def deceleration_candidates(speed_n_sources, targets, distances=None):
  """Expose only enabled, valid candidates without changing their control caps.

  A distant event may have a 250 kph approach envelope and a real endpoint.
  Conversely, sentinel road/straight-curve caps are not detected events.
  """
  candidates = []
  for speed, source in speed_n_sources:
    if source not in targets or source not in DECELERATION_SOURCE_LABELS or source == 'gas':
      continue
    target = targets[source]
    if not math.isfinite(speed) or not 0 < speed <= 250 or not math.isfinite(target):
      continue
    known_target = 0 < target < 200
    if not known_target and not 0 < speed < 200:
      continue
    distance = (distances or {}).get(source, -1.0)
    candidates.append({'source': source, 'speedKph': float(speed), 'targetKph': float(target) if known_target else 0.0,
                       'distanceM': float(distance) if math.isfinite(distance) and distance >= 0 else -1.0})
  return candidates


# Enforcement only: fixed, section, mobile and Waze/police cameras, the car's own camera and section, and school zones.
# The E2E structure leaves every other cap (curves, turns, bumps, road limits) to the model (2026-12-21, the owner).
SPEED_CAMERA_SOURCES = frozenset(("cam", "section", "police", "waze", "hda", "hda_section", "school"))
NO_SPEED_CAMERA_KPH = 250.0


def _plain_source(value) -> str:
  source = str(value or '').strip().lower()
  for suffix in (':n', ':v', ':c'):
    source = source.removesuffix(suffix)
  return source


# A camera the driver's accelerator floor may lift, by its own rule in _apply_speed_source_gas_floor (the car's camera,
# section and school zone in VehicleSpeedCameraControlMode 2, Waze always); never 'cam', 'section' or 'police'.
GAS_LIFTABLE_CAMERA_SOURCES = frozenset(("hda", "hda_section", "school", "waze"))


def e2e_speed_camera_cap(cameras, floor=None, floor_taken_from='') -> tuple[float, str]:
  """The E2E cap Carrot publishes (carrotMan.speedCameraKph/Source): the lowest of (speed, source) cameras in whole
  km/h, or (NO_SPEED_CAMERA_KPH, ''). floor: this frame's accelerator floor (km/h) and the source it was taken against.
  Taken against a camera its rule lets the pedal release, it lifts that kind as ACC does (a stock school zone warning
  is both 'school' and 'hda'), never 'cam', 'section' or 'police'; taken against a curve or a bump it lifts no camera
  (Codex review 2026-12-21)."""
  cameras = [(float(s), _plain_source(src)) for s, src in cameras
             if _plain_source(src) in SPEED_CAMERA_SOURCES and math.isfinite(s) and 0 < s < NO_SPEED_CAMERA_KPH]
  if not cameras:
    return NO_SPEED_CAMERA_KPH, ''
  speed, source = min(cameras)
  if (floor is not None and math.isfinite(floor) and speed < floor < NO_SPEED_CAMERA_KPH
      and _plain_source(floor_taken_from) in GAS_LIFTABLE_CAMERA_SOURCES):
    speed, source = min([(float(floor), 'gas')] + [c for c in cameras if c[1] not in GAS_LIFTABLE_CAMERA_SOURCES])
  return float(int(speed)), source


def speed_camera_pick(carrot_man) -> tuple[float, str]:
  """E2E longitudinal control's set speed cap from a carrotMan and its source ('gas' when the driver's accelerator
  floor lifted a camera that allows it), or (NO_SPEED_CAMERA_KPH, ''). Logs from before the published cap: the
  lowest camera candidate, no floor."""
  if carrot_man is None:
    return NO_SPEED_CAMERA_KPH, ''
  published = float(getattr(carrot_man, 'speedCameraKph', 0.0) or 0.0)
  if math.isfinite(published) and published > 0:
    if published >= NO_SPEED_CAMERA_KPH:
      return NO_SPEED_CAMERA_KPH, ''
    return float(int(published)), _plain_source(getattr(carrot_man, 'speedCameraSource', '')) or 'cam'
  return e2e_speed_camera_cap([(c.speedKph, c.source) for c in carrot_man.decelerationCandidates or ()])


def speed_camera_kph(carrot_man) -> float:
  return speed_camera_pick(carrot_man)[0]


def is_vehicle_navigation_source(source: str | None) -> bool:
  normalized = str(source or "").strip().lower()
  return normalized in VEHICLE_NAVI_SOURCES or normalized in ("cam:v", "bump:v", "school:v")


def deceleration_source_presentation(source: str | None) -> tuple[str, int]:
  """Return the actual deceleration reason and its source color mode.

  Color mode 2 is the normal deceleration orange, mode 3 is vehicle CAN
  navigation lavender, and mode 4 is external-navigation orange.
  """
  normalized = str(source or "").strip().lower()
  if not normalized:
    return "apply", 2
  if is_vehicle_navigation_source(normalized):
    return DECELERATION_SOURCE_LABELS.get(normalized, normalized[:8]), 3
  if normalized in EXTERNAL_NAVI_SOURCES or normalized.endswith(":n"):
    base = normalized.removesuffix(":n")
    return DECELERATION_SOURCE_LABELS.get(base, base[:8]), 4
  if normalized.endswith(":v"):
    base = normalized.removesuffix(":v")
    mode = 3 if base in ("cam", "section", "bump", "school") else 2
    return DECELERATION_SOURCE_LABELS.get(base, base[:8]), mode
  if normalized.endswith(":c"):
    base = normalized.removesuffix(":c")
    return DECELERATION_SOURCE_LABELS.get(base, base[:8]), 2
  return DECELERATION_SOURCE_LABELS.get(normalized, normalized[:8]), 2


def navigation_status_presentation(vehicle_available: bool, external_active: bool) -> tuple[str, int] | None:
  """Return the navigation availability badge, independent of speed control."""
  if external_active:
    return "NAVI", 4
  if vehicle_available:
    return "vNAVI", 3
  return None


def external_navigation_connected(
  legacy_remote: str | None,
  carrot_navi_connected: bool,
  *,
  external_navigation_source: str = "",
  external_navigation_active: bool = False,
) -> bool:
  """Return navigation availability from fresh inputs, not speed-control state.

  Callers must gate remote/active by the publishing service's alive/valid state.
  Keep the selected source even when stale so Navdy cannot fall back to network
  inputs. Its active flag represents verified navigation, not a Bluetooth link.
  """
  if external_navigation_source == "navdy":
    return bool(external_navigation_active)
  return bool(external_navigation_active) or bool(str(legacy_remote or "").strip()) or bool(carrot_navi_connected)
