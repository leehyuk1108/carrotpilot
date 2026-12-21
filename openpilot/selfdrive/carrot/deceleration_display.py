"""Shared display-only deceleration verdict; callers own message freshness."""
import math
from typing import NamedTuple

from openpilot.selfdrive.carrot.deceleration_source import DECELERATION_SOURCE_LABELS, SPEED_CAMERA_SOURCES, speed_camera_pick


class DecelerationState(NamedTuple):
  label: str
  phase: str
  source: str


def _source(value):
  source = str(value or '').strip().lower()
  for suffix in (':n', ':v', ':c'):
    source = source.removesuffix(suffix)
  return source


def _number(value):
  try:
    return float(value)
  except (TypeError, ValueError, OverflowError):
    return math.nan


class DecelerationPick(NamedTuple):
  state: DecelerationState
  target_kph: float   # where this slowdown ends (the curve/camera speed), else its current cap


# The comma screens' badge while E2E longitudinal control drives and nothing slows the car: a white "E2E" in the place a
# camera or curve badge takes (2026-12-21, the owner). Phase 'e2e' is neither waiting, slowing nor done: plain white.
E2E_BADGE = DecelerationState('E2E', 'e2e', 'e2e')


def e2e_driving(selfdrive, control, plan) -> bool:
  """E2E longitudinal control is engaged and in control (not overridden by the accelerator)."""
  return bool(getattr(selfdrive, 'enabled', False) and getattr(control, 'longActive', False)
              and getattr(plan, 'e2eLong', False))


def deceleration_state(car, selfdrive, control, plan, carrot) -> DecelerationState | None:
  pick = deceleration_pick(car, selfdrive, control, plan, carrot)
  return pick.state if pick is not None else None


def badge_pick(car, selfdrive, control, plan, carrot) -> DecelerationPick | None:
  """deceleration_pick for the comma screens' badge (C4, C3 NewUi): the E2E badge when E2E drives and there is no
  slowdown to show. carrot may be None (no fresh carrotMan): then only the E2E badge can show."""
  pick = deceleration_pick(car, selfdrive, control, plan, carrot) if carrot is not None else None
  if pick is None and e2e_driving(selfdrive, control, plan):
    return DecelerationPick(E2E_BADGE, 0.0)
  return pick


def deceleration_pick(car, selfdrive, control, plan, carrot) -> DecelerationPick | None:
  """deceleration_state plus the target speed of the chosen candidate (C3/C3X NewUi 1 writes it next to the reason)."""
  if any(message is None for message in (car, selfdrive, control, plan, carrot)):
    return None
  if not getattr(selfdrive, 'enabled', False) or not getattr(control, 'longActive', False):
    return None
  selected = _number(getattr(car, 'vCruise', None))
  applied_target = _number(getattr(plan, 'cruiseTarget', None))
  desired = _number(getattr(carrot, 'desiredSpeed', None))
  if not (math.isfinite(selected) and 0 < selected < 255 and math.isfinite(applied_target) and 0 < desired <= 250):
    return None

  candidates = []
  # Missing metadata in an older publisher means unknown, not completed.
  for candidate in getattr(carrot, 'decelerationCandidates', ()):
    source = _source(getattr(candidate, 'source', ''))
    cap = _number(getattr(candidate, 'speedKph', None))
    final = _number(getattr(candidate, 'targetKph', None))
    if source not in DECELERATION_SOURCE_LABELS or source == 'gas':
      continue
    if not (math.isfinite(cap) and 0 < cap <= 250 and math.isfinite(final) and 0 <= final < 200):
      continue
    if final == 0 and cap >= 200:
      continue
    distance = _number(getattr(candidate, 'distanceM', -1))
    distance = distance if math.isfinite(distance) and distance >= 0 else math.inf
    candidates.append((source, cap, final, distance))
  # E2E longitudinal control: only speed cameras lower the planner's set speed (cruiseTarget); the model handles the
  # rest, so those are not slowdowns of this car (longitudinal_planner.py, 2026-12-21).
  e2e = bool(getattr(plan, 'e2eLong', False))
  if e2e:
    candidates = [candidate for candidate in candidates if candidate[0] in SPEED_CAMERA_SOURCES]
  if not candidates:
    return None

  selected_source = _source(getattr(carrot, 'desiredSource', ''))
  # In E2E an accelerator floor overrides only when it lifted the camera cap itself, not ACC's floor over a curve or
  # bump the planner ignores (Codex review 2026-12-21: a camera cap applied showed as waiting).
  floored = speed_camera_pick(carrot)[1] == 'gas' if e2e else selected_source == 'gas'
  overridden = getattr(car, 'gasPressed', False) or getattr(car, 'brakePressed', False) or floored

  def is_applied(candidate):
    source, cap, _, _ = candidate
    if e2e:
      return not overridden and cap < selected and abs(applied_target - cap) <= 1.0
    return (not overridden and source == selected_source and desired < selected and
            abs(cap - desired) < 1.01 and abs(applied_target - desired) <= 1.0)

  # Curvature is calculated continuously; show curves only while their cap is applied.
  # Filter before selection so an unapplied curve cannot mask a pending camera.
  candidates = [candidate for candidate in candidates if candidate[0] not in ('vturn', 'route') or is_applied(candidate)]
  if not candidates:
    return None

  def priority(candidate):
    _, cap, final, distance = candidate
    # A satisfied curve/road cap must not hide a pending camera/turn slowdown.
    needs_reduction = (final > 0 and final < selected) or cap < selected
    return (0 if is_applied(candidate) else 1 if needs_reduction else 2, cap, distance, final)

  source, cap, final, _ = candidate = min(candidates, key=priority)
  applied = is_applied(candidate)
  phase = 'waiting'
  # Match the published integer cap used by the planner, never actual speed.
  if not overridden and final > 0 and (selected <= final or (applied and (cap if e2e else desired) <= final + 0.1)):
    phase = 'complete'
  elif applied:
    phase = 'decelerating'
  return DecelerationPick(DecelerationState(DECELERATION_SOURCE_LABELS[source].upper(), phase, source),
                          final if final > 0 else cap)
