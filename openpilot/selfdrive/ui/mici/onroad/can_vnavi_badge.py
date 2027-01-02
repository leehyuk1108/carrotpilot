"""Top-left ccNC maneuver card and top-center Korean lane-position badge for the comma 4."""
from openpilot.selfdrive.controls.lib.desire_lib.lane_estimator import HybridLaneEstimator, is_solid_lane_line
from openpilot.selfdrive.ui.can_vnavi import Guidance
from openpilot.system.ui.lib.text_measure import measure_text_cached
import pyray as rl

_LABELS = {1: '좌회전', 2: '우회전', 3: '왼쪽 분기', 4: '오른쪽 분기', 6: '톨게이트', 7: '유턴'}
_LANE_CHANGING_STATES = {'laneChangeStarting', 'laneChangeFinishing', 2, 3}


def _fade_color(r: int, g: int, b: int, base_a: int, alpha: float):
  return rl.Color(r, g, b, max(0, min(255, round(base_a * alpha))))


def _arrow(turn, x, y, scale, alpha: float = 1.0):
  mint = _fade_color(42, 244, 204, 255, alpha)
  left = turn in (1, 3)

  def point(u, v):
    return rl.Vector2(x + (54 - u if left else u) * scale, y + v * scale)

  def head(a, b, c):
    # Raylib only draws counterclockwise triangles. Mirroring reverses winding.
    if left:
      b, c = c, b
    rl.draw_triangle(a, b, c, mint)

  if turn == 6:
    # 톨게이트(하이패스 게이트 기둥·캐노피 + 중앙 직진 통과 화살표)
    rl.draw_line_ex(point(7, 50), point(7, 14), 6 * scale, mint)
    rl.draw_line_ex(point(47, 50), point(47, 14), 6 * scale, mint)
    rl.draw_line_ex(point(4, 14), point(16, 14), 6 * scale, mint)
    rl.draw_line_ex(point(38, 14), point(50, 14), 6 * scale, mint)
    rl.draw_line_ex(point(27, 51), point(27, 19), 11 * scale, mint)
    head(point(13, 22), point(41, 22), point(27, 2))
  elif turn == 7:
    rl.draw_line_ex(point(40, 51), point(40, 19), 10 * scale, mint)
    rl.draw_ring(point(27, 19), 8 * scale, 18 * scale, 180, 360, 18, mint)
    rl.draw_line_ex(point(14, 19), point(14, 34), 10 * scale, mint)
    head(point(0, 31), point(14, 51), point(28, 31))
  elif turn in (3, 4):
    rl.draw_line_ex(point(13, 51), point(13, 41), 12 * scale, mint)
    rl.draw_ring(point(26, 41), 7 * scale, 19 * scale, 315 if left else 180, 360 if left else 225, 8, mint)
    rl.draw_line_ex(point(16.8, 31.8), point(37, 11.6), 12 * scale, mint)
    head(point(23, 4), point(49, 30), point(49, 4))
  else:
    rl.draw_line_ex(point(11, 51), point(11, 26), 12 * scale, mint)
    rl.draw_ring(point(20, 26), 3 * scale, 15 * scale, 270 if left else 180, 360 if left else 270, 10, mint)
    rl.draw_line_ex(point(20, 17), point(30, 17), 12 * scale, mint)
    head(point(28, 2), point(28, 32), point(51, 17))


def draw_guidance(rect, font, guide: Guidance, compact: bool = False, alpha: float = 1.0):
  # 원본 ccNC 카드 그래픽과 색감을 그대로 유지한 채 좌측 상단 가용 영역(BSM y=100 위, 중앙 차로표시 x=214 왼쪽)을 최대로 키워 그린다.
  del compact
  a = max(0.0, min(1.0, float(alpha)))
  if a <= 1e-2:
    return
  scale = min(1.0, (rect.width - 328) / 208)
  if scale < .65:
    return
  x, y = round(rect.x + 4), int(rect.y + 4)
  w, h = round(208 * scale), round(94 * scale)
  box = rl.Rectangle(x, y, w, h)
  rl.draw_rectangle_rounded(box, .13, 4, _fade_color(71, 81, 96, 250, a))
  rl.draw_rectangle_gradient_v(x + 2, y + 1, w - 4, h - 2, _fade_color(86, 99, 116, 255, a), _fade_color(57, 67, 82, 255, a))
  rl.draw_rectangle_rounded_lines_ex(box, .13, 4, 1, _fade_color(199, 217, 241, 52, a))
  _arrow(guide.turn, x + 8 * scale, y + 16 * scale, 1.14 * scale, a)

  meters = max(1, round(guide.distance))
  number, unit = (str(meters), 'm') if meters < 1000 else (f'{meters / 1000:.1f}', 'km')
  size = 48 * scale
  unit_size = 24 * scale
  unit_width = measure_text_cached(font, unit, unit_size).x
  width = measure_text_cached(font, number, size).x
  size *= min(1., (120 * scale - unit_width) / max(1, width))
  width = measure_text_cached(font, number, size).x
  text_x = x + 76 * scale
  text_col = rl.WHITE if a >= 0.999 else _fade_color(255, 255, 255, 255, a)
  rl.draw_text_ex(font, number, rl.Vector2(text_x, y + 29 * scale - size * .58), size, 0, text_col)
  rl.draw_text_ex(font, unit, rl.Vector2(text_x + width + 4 * scale, y + 21 * scale), unit_size, 0, text_col)
  lbl = _LABELS[guide.turn]
  lbl_size = 25 * scale
  lbl_w = measure_text_cached(font, lbl, lbl_size).x
  lbl_size *= min(1., (124 * scale) / max(1, lbl_w))
  rl.draw_text_ex(font, lbl, rl.Vector2(text_x, y + 57 * scale), lbl_size, 0, text_col)


def draw_lane_info(rect, font, label: str):
  # 좌측 상단 대형 경로안내(x<=208)와 우측 상단 JETSON/eGPU 배지(x>=400) 사이의 상단 정중앙에 표시한다.
  if not label or rect.width < 360:
    return None
  size = 21
  pad_x, h = 12, 36
  max_w = min(108, max(92, int(rect.width - 428)))
  measured = measure_text_cached(font, label, size)
  if measured.x + pad_x * 2 > max_w:
    size *= (max_w - pad_x * 2) / max(1., measured.x)
    measured = measure_text_cached(font, label, size)
  w = max(96, min(max_w, round(measured.x + pad_x * 2)))
  x = round(rect.x + (rect.width - w) * .5)
  y = int(rect.y + 10)
  box = rl.Rectangle(x, y, w, h)
  rl.draw_rectangle_rounded(box, .24, 6, rl.Color(71, 81, 96, 244))
  rl.draw_rectangle_gradient_v(x + 2, y + 1, w - 4, h - 2, rl.Color(86, 99, 116, 250), rl.Color(57, 67, 82, 250))
  rl.draw_rectangle_rounded_lines_ex(box, .24, 6, 1, rl.Color(199, 217, 241, 56))
  tx = x + (w - measured.x) * .5
  ty = y + (h - measured.y) * .5
  rl.draw_text_ex(font, label, rl.Vector2(tx, ty), size, 0, rl.WHITE)
  return box


def _sample_y(line, idx: int) -> float | None:
  ys = getattr(line, 'y', None)
  if not ys:
    return None
  return float(ys[min(idx, len(ys) - 1)])


def _side_lane_available(outer_line, outer_prob: float, cur_line, road_edge) -> bool:
  cur_y = _sample_y(cur_line, 10)
  outer_y = _sample_y(outer_line, 10)
  edge_y = _sample_y(road_edge, 10)
  edge_far_y = _sample_y(road_edge, 14)
  if cur_y is None or edge_y is None:
    return False
  dist_edge = abs(cur_y - edge_y)
  dist_edge_far = abs(cur_y - (edge_y if edge_far_y is None else edge_far_y))
  dist_lane = abs(cur_y - outer_y) if outer_y is not None else dist_edge
  lane_w = min(dist_lane, dist_edge)
  return (outer_prob > 0.5 and lane_w > 2.5) or (dist_edge > 2.5 and dist_edge_far > 2.5)


class LaneInfoHud:
  """표시 전용 차로 추정기: 순정 CAN 차로 수(0x4B4/vNAVI)와 비전·차선 색상·레이더를 융합해 '2차로/5차로' 형식을 생성한다."""

  def __init__(self):
    self._estimator = HybridLaneEstimator()
    self._last_model_frame = -1
    self._last_cs_frame = -1
    self._was_changing_lane = False
    self._change_dir = ''
    self._label: str | None = None

  def reset(self):
    self._estimator = HybridLaneEstimator()
    self._last_model_frame = -1
    self._last_cs_frame = -1
    self._was_changing_lane = False
    self._change_dir = ''
    self._label = None

  def update(self, sm, started_frame: int) -> str | None:
    if not (sm.valid.get('carState') and sm.alive.get('carState') and sm.recv_frame.get('carState', 0) >= started_frame):
      self.reset()
      return None
    cs = sm['carState']
    if not getattr(cs, 'canValid', True) or getattr(cs, 'canTimeout', False):
      self.reset()
      return None
    gear_str = str(getattr(cs, 'gearShifter', 'drive') or 'drive').lower()
    if gear_str.endswith(('park', 'reverse')):
      self._label = None
      return None

    model_fresh = bool(
      sm.valid.get('modelV2') and sm.alive.get('modelV2') and
      sm.recv_frame.get('modelV2', 0) >= started_frame
    )
    model = sm['modelV2'] if model_fresh else None
    r_edges = getattr(model, 'roadEdges', None) if model is not None else None
    l_lines = getattr(model, 'laneLines', None) if model is not None else None
    l_probs = getattr(model, 'laneLineProbs', None) if model is not None else None
    vision_ready = bool(
      r_edges and len(r_edges) >= 2 and l_lines and len(l_lines) >= 4 and l_probs and len(l_probs) >= 4 and
      _sample_y(r_edges[0], 0) is not None and _sample_y(r_edges[1], 0) is not None
    )

    navi_cur = int(getattr(cs, 'vehicleNaviCurrentLane', 0) or 0)
    navi_cnt = int(getattr(cs, 'vehicleNaviLaneCount', 0) or 0)
    mapped_cnt = int(getattr(cs, 'vehicleNaviMappedLaneCount', 0) or 0)
    nav_lane, nav_count = (navi_cur, navi_cnt) if (1 <= navi_cur <= navi_cnt < 15) else (0, 0)
    eff_mapped = mapped_cnt or (navi_cnt if (1 <= navi_cnt <= 6 and nav_lane == 0) else 0)

    ext_cnt = 0
    if sm.valid.get('carrotMan') and sm.alive.get('carrotMan') and sm.recv_frame.get('carrotMan', 0) >= started_frame:
      cm = sm['carrotMan']
      if getattr(cm, 'externalRouteActive', False) or getattr(cm, 'externalNavigationActive', False):
        ext_cnt = int(getattr(cm, 'atcLaneCount', 0) or 0)

    if not (vision_ready or eff_mapped > 0 or nav_lane > 0):
      self._label = None
      return None

    model_frame = sm.recv_frame.get('modelV2', -1) if model_fresh else -1
    cs_frame = sm.recv_frame.get('carState', -1)
    if vision_ready:
      if model_frame == self._last_model_frame and self._label is not None:
        return self._label
      self._last_model_frame = model_frame
    else:
      if cs_frame == self._last_cs_frame and self._label is not None:
        return self._label
      self._last_cs_frame = cs_frame

    left_edge_m = right_edge_m = 0.0
    cur_lane_w = HybridLaneEstimator.DEFAULT_LANE_W
    left_avail = right_avail = False
    if vision_ready:
      left_edge_m = abs(_sample_y(r_edges[0], 0) or 0.0)
      right_edge_m = abs(_sample_y(r_edges[1], 0) or 0.0)
      y1, y2 = _sample_y(l_lines[1], 0), _sample_y(l_lines[2], 0)
      if y1 is not None and y2 is not None and float(l_probs[1]) >= 0.4 and float(l_probs[2]) >= 0.4:
        w_est = abs(y2 - y1)
        if 2.7 <= w_est <= 4.5:
          cur_lane_w = w_est
      left_avail = _side_lane_available(l_lines[0], float(l_probs[0]), l_lines[1], r_edges[0])
      right_avail = _side_lane_available(l_lines[3], float(l_probs[3]), l_lines[2], r_edges[1])

    meta = getattr(model, 'meta', None) if model is not None else None
    lc_raw = getattr(meta, 'laneChangeState', 'off') if meta is not None else 'off'
    lc_name = getattr(lc_raw, 'raw', lc_raw)
    changing = lc_raw in _LANE_CHANGING_STATES or str(lc_name) in _LANE_CHANGING_STATES
    if changing:
      if getattr(cs, 'leftBlinker', False):
        self._change_dir = 'left'
      elif getattr(cs, 'rightBlinker', False):
        self._change_dir = 'right'
      self._was_changing_lane = True
    elif self._was_changing_lane:
      if self._change_dir:
        self._estimator.notify_lane_change_completed(self._change_dir, cur_lane_w)
      self._was_changing_lane = False
      self._change_dir = ''

    controlled = bool(
      getattr(cs, 'vehicleNaviControlledAccessRoad', False) or
      getattr(cs, 'naviMotorway', False) or
      getattr(cs, 'vehicleNaviCurveRoadAllowed', False)
    )
    left_raw = int(getattr(cs, 'leftLaneLine', 0) or 0)
    right_raw = int(getattr(cs, 'rightLaneLine', 0) or 0)
    left_solid = is_solid_lane_line(left_raw)
    right_solid = is_solid_lane_line(right_raw)
    left_yellow = (left_raw // 10 == 2) and left_solid and not (controlled and left_avail)

    left_leads, right_leads = (), ()
    if sm.valid.get('radarState') and sm.alive.get('radarState') and sm.recv_frame.get('radarState', 0) >= started_frame:
      rs = sm['radarState']
      left_leads = tuple(getattr(rs, 'leadsLeft', ()) or ()) + tuple(getattr(rs, 'leadsLeft2', ()) or ())
      right_leads = tuple(getattr(rs, 'leadsRight', ()) or ()) + tuple(getattr(rs, 'leadsRight2', ()) or ())

    est = self._estimator.update(
      navi_current_lane=nav_lane,
      navi_lane_count=nav_count,
      mapped_lane_count=eff_mapped,
      external_lane_count=ext_cnt,
      controlled=controlled,
      lane_width_m=cur_lane_w,
      left_road_edge_m=left_edge_m,
      right_road_edge_m=right_edge_m,
      left_lane_available=left_avail,
      right_lane_available=right_avail,
      left_line_yellow=left_yellow,
      left_line_blue=controlled and (left_raw // 10 == 3),
      left_line_solid=left_solid,
      right_line_solid=right_solid,
      left_line_dashed=(left_raw in (10, 15, 30, 35)) or (controlled and left_raw in (20, 25)),
      right_line_dashed=(right_raw in (10, 15, 30, 35)) or (controlled and right_raw in (20, 25)),
      left_blindspot=bool(getattr(cs, 'leftBlindspot', False)),
      right_blindspot=bool(getattr(cs, 'rightBlindspot', False)),
      left_radar_leads=left_leads,
      right_radar_leads=right_leads,
      v_ego=float(getattr(cs, 'vEgo', 0.0) or 0.0),
    )

    total = est.total_lanes or eff_mapped
    cur = est.current_lane if (1 <= est.current_lane <= total) else 0
    if cur >= 1 and total >= 1:
      self._label = f'{cur}차로/{total}차로'
    elif total >= 1:
      self._label = f'-/{total}차로'
    else:
      self._label = None
    return self._label
