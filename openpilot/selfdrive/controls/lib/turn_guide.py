"""단방향·상한 제한형 좌회전 안쪽 쏠림 보정 (기본 스무딩 및 한계 제한 이전 적용)."""
import math

from openpilot.cereal import car, log


def guide_target(raw, model, cs, now_ns, params=None, *, mode=None):
  # 선택된 조향 채널에만 적용하며 차로변경 요청이나 반대 방향 역조향으로 전이하지 않는다.
  if not hasattr(model, "turnGuide"):
    return raw
  if mode is None:
    try:
      mode = params.get_int("WideTurnGuide") if params is not None else 0
    except Exception:
      mode = 0
  if mode != 2:
    return raw
  guide = model.turnGuide
  if (guide.mode != 2 or guide.phase != 2 or not 4 <= guide.support <= guide.matches or guide.exitPair
      or not 2 <= guide.entryLane <= guide.entryCount <= 12 or guide.color not in (1, 2)
      or not .45 <= guide.pathError <= 1.8 or not -3. <= guide.centerY <= -.35
      or not -.08 <= guide.curvature < 0. or not math.isfinite(raw) or raw >= -.01
      or abs(guide.curvature - 2 * guide.centerY / (64 + guide.centerY**2)) > 1e-6
      or len(model.laneLineProbs) < 3 or not all(0 <= model.laneLineProbs[i] < .35 for i in (1, 2))
      or not model.timestampEof or not 0 <= now_ns - model.timestampEof < 150_000_000
      or model.meta.desire != log.Desire.turnLeft or model.meta.laneChangeState != log.LaneChangeState.off
      or not cs.canValid or cs.canTimeout or cs.gearShifter != car.CarState.GearShifter.drive
      or not cs.leftBlinker or cs.rightBlinker or cs.leftBlindspot or cs.rightBlindspot
      or cs.gasPressed or cs.brakePressed or cs.steeringPressed or cs.standstill
      or not 2.5 <= cs.vEgo <= 8.33 or not 10. <= cs.steeringAngleDeg <= 175.
      or cs.naviMotorway or cs.vehicleNaviControlledAccessRoad or cs.naviRoundabout):
    return raw
  # 양(+)의 감쇠 변화량만 허용하여 원래 요청의 최대 10%, 곡률 0.004(1/m), 횡가속 0.12 m/s² 이내로 제한한다.
  delta = min(.10 * -raw, .004, .12 / cs.vEgo**2, .30 * max(0., guide.curvature - raw - .003))
  return raw + min(1., (guide.support - 3) / 6) * delta
