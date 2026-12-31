"""Vehicle capabilities with strict GM / EV6 / Elantra AD isolation."""
from dataclasses import dataclass, fields
import json
import math
from pathlib import Path

# 기존 HLPilot 동작을 100% 그대로 유지해야 하는 제외 차종 목록
EXCLUDED_FINGERPRINTS = frozenset({
  "KIA_EV6",
  "KIA_EV6_PE",
  "HYUNDAI_ELANTRA",
})

# HyundaiFlags.CANFD 비트값 (values.py 순환 임포트 방지: HyundaiFlags.CANFD == 2 ** 13)
_HYUNDAI_CANFD_FLAG = 2 ** 13
_HYUNDAI_CORNER_RADAR_241_EXT_FLAG = 2 ** 21
_HYUNDAI_CANFD_REAR_BSM_EXT_FLAG = 2 ** 25


@dataclass(frozen=True, slots=True)
class DriveProfile:
  require_drive_gear: bool = False
  turn_brake_guard: bool = False
  accel_transitions: bool = False
  poll_live_tracks: bool = False
  early_route_turn: bool = False
  narrow_curve: bool = False
  lead_margin: bool = False
  propulsion_guard: bool = False
  lane_change_rise_mps3: float = 0.
  ignored_lead_cap_mps2: float = 0.
  closing_merge_coast: bool = False
  # Fused lane, passing and return checks share one state machine and rear-track contract.
  lane_clear_s: float = 0.
  prefer_second_lane: bool = False
  route_notice: bool = False
  turn_apex: bool = False
  jetlink_handback: bool = False
  # These options require the corresponding Hyundai signal adapters.
  hyundai_city_signal: bool = False
  hyundai_angle_damping: bool = False
  hyundai_pass_recovery: bool = False
  hyundai_steering_release_only: bool = False
  hyundai_stop_motion: bool = False
  hyundai_lead_restart: bool = False
  hyundai_wrapped_nav: bool = False


_DISABLED = DriveProfile()


def _decode(values) -> DriveProfile:
  if not isinstance(values, dict):
    return _DISABLED
  try:
    profile = DriveProfile(**values)
    for field in fields(profile):
      value = getattr(profile, field.name)
      if field.type is bool:
        if type(value) is not bool:
          return _DISABLED
      elif type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        return _DISABLED
    if (profile.lane_change_rise_mps3 > 0) != (profile.ignored_lead_cap_mps2 > 0):
      return _DISABLED
    if (profile.prefer_second_lane or profile.hyundai_city_signal) and not profile.lane_clear_s:
      return _DISABLED
    return profile
  except (TypeError, OverflowError):
    return _DISABLED


def _load_profiles() -> dict[str, DriveProfile]:
  try:
    data = json.loads(Path(__file__).with_suffix(".json").read_bytes())
  except (OSError, ValueError):
    return {}
  return {key: _decode(value) for key, value in data.items() if key} if isinstance(data, dict) else {}


_PROFILES = _load_profiles()


def is_hyundai_canfd_enhanced(CP) -> bool:
  """현대·기아·제네시스 CAN-FD 전용 격리 가드 (GM·EV6·엘란트라 AD는 항상 False)."""
  if CP is None or getattr(CP, "brand", "") != "hyundai":
    return False
  fp = getattr(CP, "carFingerprint", "")
  if fp in EXCLUDED_FINGERPRINTS:
    return False
  return bool(int(getattr(CP, "flags", 0)) & _HYUNDAI_CANFD_FLAG)


def is_hyundai_brand_isolated(CP) -> bool:
  """현대·기아·제네시스 브랜드 격리 가드 (GM은 항상 False, 외부 보드 깜빡이·현기 OBD용)."""
  return CP is not None and getattr(CP, "brand", "") == "hyundai"


def has_hyundai_auto_overtake_support(CP) -> bool:
  """현대·기아·제네시스 자동 추월·복귀 허용 가드 (후측방 BSM + 전방 레이더 필수, GM·EV6·엘란트라 AD 제외)."""
  if not is_hyundai_brand_isolated(CP) or getattr(CP, "passive", False):
    return False
  if getattr(CP, "carFingerprint", "") in EXCLUDED_FINGERPRINTS:
    return False
  if getattr(CP, "radarUnavailable", True):
    return False
  flags = int(getattr(CP, "flags", 0))
  ext_flags = int(getattr(CP, "extFlags", 0))
  if flags & _HYUNDAI_CANFD_FLAG:
    # CAN-FD: 전방 전용 0x1E5만 있는 차량은 제외하고 후측방 0x1BA(CANFD_REAR_BSM) 또는 GV80 0x241 코너레이더가 확인된 차량만 허용
    has_rear_corner = bool(ext_flags & (_HYUNDAI_CANFD_REAR_BSM_EXT_FLAG | _HYUNDAI_CORNER_RADAR_241_EXT_FLAG))
    return has_rear_corner and (bool(getattr(CP, "enableBsm", False)) or bool(ext_flags & _HYUNDAI_CORNER_RADAR_241_EXT_FLAG))
  return bool(getattr(CP, "enableBsm", False))


def drive_profile(fingerprint: str) -> DriveProfile:
  """정확한 핑거프린트 기준 프로필 조회 (제외 차종은 항상 비활성)."""
  if fingerprint in EXCLUDED_FINGERPRINTS:
    return _DISABLED
  return _PROFILES.get(fingerprint, _DISABLED)


def drive_profile_for_cp(CP) -> DriveProfile:
  """CarParams 기준 프로필 조회: 현기 CAN-FD 자동 적용, GM·EV6·엘란트라 AD 자동 제외."""
  if not is_hyundai_canfd_enhanced(CP):
    return _DISABLED
  fp = getattr(CP, "carFingerprint", "")
  if fp in _PROFILES:
    return _PROFILES[fp]
  return _PROFILES.get("_HYUNDAI_CANFD_DEFAULT", _DISABLED)
