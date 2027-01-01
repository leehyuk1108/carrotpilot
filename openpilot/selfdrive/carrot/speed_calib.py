"""GPS 도플러 실속도 기반 휠 속도 오차 보정기 (GpsSpeedCalib).

GPS 도플러 속도와 0.35초 전 carState.vEgo를 매칭해 실제 속도 비율 k = true_speed / vEgo를
누적 중앙값 히스토그램으로 학습하며, GpsSpeedCalib 토글 ON 시에만 과속카메라·구간단속 목표 속도를 보정한다.
"""
import math
from collections import deque

from openpilot.common.swaglog import cloudlog

GPS_LAG_NS = int(0.35 * 1e9)
MATCH_TOL_NS = int(0.06 * 1e9)  # carrot_man 20Hz 루프 기준 1주기 이내 타임스탬프 매칭
MIN_SPEED = 10.0  # m/s (36 km/h 이상)
MAX_ACCEL = 0.3
MAX_STEER_DEG = 5.0
MAX_GRADE = 0.02  # |vNED down| / speed (< 2% 평지)
MAX_H_ACC = 5.0  # m
MAX_SPEED_ACC = 0.5  # m/s

BIN_LO, BIN_STEP, N_BINS = 0.90, 0.0005, 401  # 0.90 .. 1.10
MIN_SAMPLES = 300  # 고속도로 정속 직진 약 5분 분량 이상 수집 후에만 적용
SAVE_PERIOD_S = 60.
W_CAP = 30000.0
K_MIN, K_MAX = 0.90, 1.05


def bin_of(ratio):
  return round((ratio - BIN_LO) / BIN_STEP)


def hist_median(hist):
  """희소 {bin: count} 히스토그램의 중앙값 비율 (비어 있으면 0.0)."""
  half, acc = sum(hist.values()) / 2.0, 0.0
  for i in sorted(hist):
    acc += hist[i]
    if acc >= half > 0:
      return BIN_LO + i * BIN_STEP
  return 0.0


def camera_target_kph(target_kph, k, v_clu_ratio):
  """실속도 기준 단속카메라 목표 속도를 carrotMan.desiredSpeed용 계기판 km/h로 변환한다."""
  if not K_MIN <= k <= K_MAX or not 0.5 < v_clu_ratio < math.inf or target_kph >= 250 or target_kph <= 0:
    return target_kph
  return target_kph / (k * v_clu_ratio)


class GpsSpeedCalib:
  def __init__(self, params):
    self.params = params
    self.hist = {}
    self.n = self.n_saved = 0
    self.cs_buf = deque(maxlen=32)
    self.started = False
    self.last_gps_ns = 0
    self.last_save_ns = 0

  def load(self):
    try:
      raw = self.params.get("GpsSpeedHist")
    except Exception:
      raw = None
    try:
      hist = {int(i): float(c) for i, c in (raw or {}).items()}
      hist = {i: c for i, c in hist.items() if 0 <= i < N_BINS and 0 < c <= W_CAP}
    except (AttributeError, TypeError, ValueError):
      cloudlog.warning(f"GpsSpeedCalib: bad GpsSpeedHist {raw!r:.80}, starting empty")
      hist = {}
    if not hist:
      try:
        k = self.params.get_float("GpsSpeedRatio")
        w = self.params.get_float("GpsSpeedRatioWeight")
      except Exception:
        k, w = 0.0, 0.0
      if K_MIN <= k <= K_MAX and 0 < w < math.inf:
        hist = {bin_of(k): min(w, W_CAP)}
    self.hist, self.n, self.n_saved = hist, 0, 0

  def add_ratio(self, ratio):
    if not math.isfinite(ratio):
      return
    i = bin_of(ratio)
    if 0 <= i < N_BINS:
      self.hist[i] = self.hist.get(i, 0.0) + 1
      self.n += 1

  def median(self):
    return hist_median(self.hist)

  def update(self, sm, gps_service):
    started = sm.alive['deviceState'] and sm['deviceState'].started
    if self.started and not started:
      self.finish()
    if started and not self.started:
      self.load()
      self.last_save_ns = sm.logMonoTime['deviceState']
    self.started = started
    if not started:
      return
    now_ns = sm.logMonoTime['deviceState']
    if now_ns - self.last_save_ns > SAVE_PERIOD_S * 1e9 and self.save() is not None:
      self.last_save_ns = now_ns

    if sm.updated['carState']:
      cs = sm['carState']
      ok = (cs.vEgo > MIN_SPEED and abs(cs.aEgo) < MAX_ACCEL and abs(cs.steeringAngleDeg) < MAX_STEER_DEG and
            not cs.standstill)
      self.cs_buf.append((sm.logMonoTime['carState'], ok, cs.vEgo))

    if gps_service not in sm.logMonoTime:
      return
    gps_ns = sm.logMonoTime[gps_service]
    if not sm.updated[gps_service] or gps_ns == self.last_gps_ns:
      return
    self.last_gps_ns = gps_ns
    gps = sm[gps_service]
    if not (gps.hasFix and gps.horizontalAccuracy < MAX_H_ACC and gps.speedAccuracy < MAX_SPEED_ACC and
            gps.speed > MIN_SPEED and len(gps.vNED) == 3 and abs(gps.vNED[2]) < MAX_GRADE * gps.speed):
      return
    want = gps_ns - GPS_LAG_NS
    best = min(self.cs_buf, key=lambda s: abs(s[0] - want), default=None)
    if best is None or abs(best[0] - want) > MATCH_TOL_NS or not best[1]:
      return
    self.add_ratio(gps.speed / best[2])

  def save(self):
    if self.n <= self.n_saved:
      return None
    total = sum(self.hist.values())
    if total > W_CAP:
      self.hist = {i: c * W_CAP / total for i, c in self.hist.items()}
    self.hist = {i: round(c, 2) for i, c in self.hist.items() if round(c, 2) > 0}
    total = sum(self.hist.values())
    k = min(K_MAX, max(K_MIN, self.median())) if total >= MIN_SAMPLES else 0.0
    try:
      self.params.put("GpsSpeedHist", self.hist)
      self.params.put_float("GpsSpeedRatio", k)
      self.params.put_float("GpsSpeedRatioWeight", total)
    except Exception:
      return None
    self.n_saved = self.n
    cloudlog.info(f"GpsSpeedCalib: +{self.n} this drive -> k {k:.4f} total {total:.0f}")
    return k, total

  def finish(self):
    out = self.save()
    self.n = self.n_saved = 0
    self.cs_buf.clear()
    return out
