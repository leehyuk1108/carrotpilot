"""HUD layout 2 (ClusterHudDisplayMode 2) for the 1920x480 TURZX 9.2-inch panel: pure geometry and presentation.

Left: speed, speed limit, gear, set speed with follow-gap bars and an acceleration bar. Middle: a road scene from
the model (road edges, lane lines, planned path) and the radar (moving tracks, the first lead in blue, oncoming cars
dimmed, stationary returns left out). Right: the next maneuver when navigation is running, otherwise the car's own
readings. Everything here is free of raylib so it can be tested on a Mac; cluster_renderer.py does the drawing.

Coordinates are design pixels (1920x480). Lateral distances are right-positive metres, as in the rest of the cluster
(radar yRel is negated before it gets here, model y is already right-positive). Forward distances are compressed the
same way as the 3D view: screen depth z = Z_NEAR + forward * Z_SCALE.
"""
from __future__ import annotations

import bisect
import math
import time
import zlib
from dataclasses import dataclass, replace
from pathlib import Path

try:
  from cluster_models import (ClusterUiState, DetectedVehicle, HudAutoHold, HudRouteGuidance, HudVehicleInfo, ModelPathPoint,
                              TripReportState)
  import cluster_config as _cfg
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.cluster_models import (
    ClusterUiState, DetectedVehicle, HudAutoHold, HudRouteGuidance, HudVehicleInfo, ModelPathPoint, TripReportState,
  )
  from openpilot.selfdrive.carrot.cluster import cluster_config as _cfg

Color = tuple[int, int, int, int]


@dataclass(frozen=True, slots=True)
class Layout2Palette:
  bg0: Color
  bg1: Color
  fg: Color
  fg2: Color
  fg3: Color
  line: Color
  card: Color
  card_line: Color
  traffic_free: Color   # the traffic bar's sections, as the Navdy HUD coloured them
  traffic_slow: Color
  traffic_jam: Color
  traffic_unknown: Color   # no traffic information for that stretch
  pill: Color
  accent: Color
  accent_soft: Color
  lead: Color
  warn: Color
  bsm: Color
  red: Color
  road: Color
  lane: Color
  car: Color
  car_top: Color
  ego: Color
  ego_top: Color
  shadow_alpha: float
  body_bottom_alpha: float
  glass_bottom_alpha: float
  alert_bg: Color
  alert_icon_text: Color


def _a(rgb: int, alpha: float = 1.0) -> Color:
  return (rgb >> 16) & 0xFF, (rgb >> 8) & 0xFF, rgb & 0xFF, int(round(alpha * 255))


DARK = Layout2Palette(
  bg0=_a(0x07090D), bg1=_a(0x0D1219), fg=_a(0xF3F6F9), fg2=_a(0x97A2B0), fg3=_a(0x5B6575),
  line=_a(0xFFFFFF, .07), card=_a(0xFFFFFF, .035), card_line=_a(0xFFFFFF, .08), traffic_free=_a(0x30D158),
  traffic_slow=_a(0xFF9F0A), traffic_jam=_a(0xFF453A), traffic_unknown=_a(0xFFFFFF, .3), pill=_a(0x07090D, .86),
  accent=_a(0x36D7BF), accent_soft=_a(0x7CF0DD), lead=_a(0x58A8FF), warn=_a(0xFFB547), bsm=_a(0xFF9858),
  red=_a(0xFF4D4F), road=_a(0x2C3644), lane=_a(0xC4D0DE, .62), car=_a(0x5F6B7B), car_top=_a(0x2A323D),
  ego=_a(0xE9EEF3), ego_top=_a(0x9AA6B3), shadow_alpha=.55, body_bottom_alpha=.62, glass_bottom_alpha=.9,
  alert_bg=_a(0x111821, .94), alert_icon_text=_a(0x07090D),
)
LIGHT = Layout2Palette(
  bg0=_a(0xE9EDF2), bg1=_a(0xF8F9FB), fg=_a(0x0E141B), fg2=_a(0x5D6876), fg3=_a(0x9AA3AF),
  line=_a(0x0A141E, .08), card=_a(0xFFFFFF, .72), card_line=_a(0x0A141E, .08), traffic_free=_a(0x22A653),
  traffic_slow=_a(0xE58A00), traffic_jam=_a(0xE5383B), traffic_unknown=_a(0x0A141E, .25), pill=_a(0xE9EDF2, .9),
  accent=_a(0x10A892), accent_soft=_a(0x7CF0DD), lead=_a(0x2F7FE6), warn=_a(0xE08A00), bsm=_a(0xE8711E),
  red=_a(0xE5383B), road=_a(0xD9DEE5), lane=_a(0x465262, .55), car=_a(0x9AA4B1), car_top=_a(0xC9D0D8),
  ego=_a(0xFFFFFF), ego_top=_a(0xB8C2CD), shadow_alpha=.2, body_bottom_alpha=.82, glass_bottom_alpha=.55,
  alert_bg=_a(0xFFFFFF, .95), alert_icon_text=_a(0xFFFFFF),
)


def layout2_palette(is_dark: bool) -> Layout2Palette:
  return DARK if is_dark else LIGHT


# --- road scene projection -----------------------------------------------------------------------------------------
SCENE_LEFT = 520.0
SCENE_WIDTH = 880.0
SCENE_CENTER_X = SCENE_LEFT + SCENE_WIDTH * 0.5
HORIZON_Y = 74.0
FOCAL = 520.0
CAMERA_HEIGHT_M = 3.9
Z_NEAR = 6.2
Z_SCALE = 0.3
ROAD_NEAR_M = -6.2  # Keep the ground and lines below the screen in layout 3. Match rust/visuals/src/cluster.rs.
SCENE_FAR_M = 92.0
PATH_FAR_M = 70.0
PATH_NEAR_M = 1.5   # starts under the ego's rear, so it does not show between the ego's wheels
LINE_FADE_M = 95.0
# The road and its lines stay solid out to here and fade out only over the far end (SCENE_FAR_M, LINE_FADE_M); a
# gradient over the whole length started fading a few car lengths ahead.
FAR_FADE_FROM_M = 40.0
SIDE_FADE_FRACTION = 0.16
CAR_WIDTH_M = 1.86
CAR_HEIGHT_M = 1.44
EGO_DEPTH = Z_NEAR - 0.1
STATIONARY_MPS = 2.0
# A car closer than this in our own lane would be drawn inside the ego car (distance is compressed); it is placed
# just ahead of the ego instead, partly behind its roof. Labels keep the real distance. 11 m (was 7) since the
# three-view sedan is low: its rear glass and roof still show over the ego roof (38 px; the old sedan at 7 m: 42).
NEAR_DRAW_FORWARD_M = 11.0
NEAR_DRAW_LATERAL_M = 2.2
TRACK_MAX_FORWARD_M = 90.0
TRACK_MAX_LATERAL_M = 9.0
LEAD_MATCH_SCORE = 4.0
# What the GM front camera says an object is (cluster_gm_camera.py) goes to the radar track at its place, as in the
# carrot web's 3D view (a raw radar target that near a camera object is that object). Camera objects no radar track
# matches (people, often motorcycles) are drawn from the camera alone.
CAMERA_MATCH_FORWARD_M = 5.0
CAMERA_MATCH_LATERAL_M = 1.8
CAMERA_ONLY_SPEED_MPS = 10.0   # the camera gives no speed: moving with traffic (oncoming: toward us), as in the web
SEEN_ROUND_S = 0.5            # it has to say for so long that he goes the other way
SEEN_STILL_MPS = 4.0          # what the Jetson says of the speed of one that stands still is seldom more
BESIDE_COVER_FORWARD_M = 6.0  # who is seen through our windows is right beside us: one farther ahead is another
BESIDE_MAX_S = 0.7
SEEN_MAX_S, SEEN_BUMPER_M = 0.5, 1.52          # the Jetson says how far ahead of the camera somebody is, the radar how far ahead of the bumper
KIND_HOLD_S = 0.6              # a drawn object changes kind only once the camera keeps the new class this long
# A front-radar track the camera does not confirm is drawn only once it has been tracked this long without a break.
# Barriers, tunnel walls and median strips return points for 0.1-0.5 s, sometimes with a moving speed, and each one
# flashed a car (user report 2026-12-02). Traverse logs (4 drives, 125 min, ego > 8 m/s): radar points within 60 m the
# camera never confirmed lasted 0.24 s at the median; with this hold the ones drawn under a second fell from 221 to 4
# while every camera-confirmed car is still drawn at once (pretty mode's RADAR_HOLD_S is the same).
RADAR_HOLD_S = 0.8
# [width, height] in metres of each kind's sprite, for the shadow, the lead ring and the flat stand-in
KIND_SIZE_M = {"car": (CAR_WIDTH_M, CAR_HEIGHT_M), "truck": (2.3, 2.8), "moto": (0.77, 1.7), "ped": (0.6, 1.75)}
# The other road users are drawn at this fraction of their true size, the ego's own (EGO_SPRITE_SCALE). With the old
# boxy Navdy sedan a car beside us came out as big as our Traverse at this scale, and too small at 0.76 (user reports
# 2026-12-12); the three-view sedan is low like a real one: ~0.91 of the ego's width and ~0.78 of its height on screen
# (a real sedan beside a Traverse: ~0.92 and ~0.80). Places on the road are not scaled.
VEHICLE_SCALE = 0.88
KIND_FAMILY = {"car": "vehicle", "truck": "vehicle", "moto": "moto", "ped": "ped"}
LANE_DASH_PERIOD_M = 12.0
LANE_DASH_LENGTH_M = 4.0
LANE_WIDTH_SOLID_M = 0.16
LANE_WIDTH_DASHED_M = 0.15
ROAD_EDGE_WIDTH_M = 0.12
ROAD_EDGE_ALPHA = 0.45
PATH_HALF_WIDTH_M = 0.85
FALLBACK_ROAD_HALF_WIDTH_M = 5.4
# Alert banner (replaces the layout-1 stroked text): a card under the status chip.
ALERT_TOP_Y = 82.0
ALERT_MIN_W = 320.0
ALERT_MAX_TEXT_W = 700.0


def scene_depth(forward_m: float) -> float:
  return Z_NEAR + forward_m * Z_SCALE


def car_depth(forward_m: float, lateral_m: float) -> float:
  if abs(lateral_m) < NEAR_DRAW_LATERAL_M:
    forward_m = max(forward_m, NEAR_DRAW_FORWARD_M)
  return scene_depth(forward_m)


def project_depth(lateral_m: float, depth: float) -> tuple[float, float]:
  return SCENE_CENTER_X + FOCAL * lateral_m / depth, HORIZON_Y + FOCAL * CAMERA_HEIGHT_M / depth


def project(lateral_m: float, forward_m: float) -> tuple[float, float]:
  return project_depth(lateral_m, scene_depth(forward_m))


def side_fade(x: float) -> float:
  """The scene fades to nothing at its left and right edges (the mock's horizontal mask)."""
  t = (x - SCENE_LEFT) / SCENE_WIDTH
  if t <= 0.0 or t >= 1.0:
    return 0.0
  edge = min(t, 1.0 - t)
  return min(1.0, edge / SIDE_FADE_FRACTION)


def far_fade(forward_m: float, far_m: float) -> float:
  """1 out to FAR_FADE_FROM_M, then a smoothstep down to 0 at far_m."""
  t = max(0.0, min(1.0, (forward_m - FAR_FADE_FROM_M) / max(1.0, far_m - FAR_FADE_FROM_M)))
  return 1.0 - t * t * (3.0 - 2.0 * t)


def distance_fade(forward_m: float) -> float:
  return far_fade(forward_m, LINE_FADE_M)


def lateral_at(points: tuple[ModelPathPoint, ...], forward_m: float, shift_m: float = 0.0) -> float | None:
  """Lateral offset of a model line at a forward distance; flat before the first point and after the last."""
  if not points:
    return None
  if forward_m <= points[0].forward_m:
    return points[0].lateral_m + shift_m
  for a, b in zip(points, points[1:], strict=False):
    if b.forward_m >= forward_m:
      span = b.forward_m - a.forward_m
      t = 0.0 if span <= 1e-6 else (forward_m - a.forward_m) / span
      return a.lateral_m + (b.lateral_m - a.lateral_m) * t + shift_m
  return points[-1].lateral_m + shift_m


def forward_samples(start_m: float, end_m: float, step_floor: float = 0.5, step_scale: float = 0.04) -> list[float]:
  """Denser near the car, sparser far away (the projection squeezes distance)."""
  xs = []
  x = start_m
  while x <= end_m + 1e-6:
    xs.append(x)
    x += max(step_floor, (x + 2.0) * step_scale)
  if xs[-1] < end_m:
    xs.append(end_m)
  return xs


@dataclass(frozen=True, slots=True)
class StripSample:
  left: tuple[float, float]
  right: tuple[float, float]
  forward_m: float


def ribbon(points: tuple[ModelPathPoint, ...], start_m: float, end_m: float, half_width_m: float,
           step_floor: float = 0.3, step_scale: float = 0.03, outer_extra_m: float = 0.0) -> list[StripSample]:
  """A ribbon of constant real width along a model line, projected to the screen (left/right pairs)."""
  out: list[StripSample] = []
  for x in forward_samples(start_m, end_m, step_floor, step_scale):
    lat = lateral_at(points, max(0.0, x))
    if lat is None:
      return []
    depth = scene_depth(x)
    out.append(StripSample(project_depth(lat - half_width_m - outer_extra_m, depth),
                           project_depth(lat + half_width_m + outer_extra_m, depth), x))
  return out


def road_surface(left_edge: tuple[ModelPathPoint, ...], right_edge: tuple[ModelPathPoint, ...],
                 center: tuple[ModelPathPoint, ...]) -> list[StripSample]:
  """Road surface between the model road edges (0.3 m past each), from just behind the car to SCENE_FAR_M.

  Without road edges the surface is a fixed-width band around the planned path (or straight ahead)."""
  out: list[StripSample] = []
  for x in forward_samples(ROAD_NEAR_M, SCENE_FAR_M):
    fx = max(0.0, x)
    left = lateral_at(left_edge, fx)
    right = lateral_at(right_edge, fx)
    if left is None or right is None or right - left < 2.0:
      mid = lateral_at(center, fx) or 0.0
      left, right = mid - FALLBACK_ROAD_HALF_WIDTH_M, mid + FALLBACK_ROAD_HALF_WIDTH_M
    depth = scene_depth(x)
    out.append(StripSample(project_depth(left - 0.3, depth), project_depth(right + 0.3, depth), x))
  return out


def side_fade_columns(samples: list[StripSample]) -> list[list[tuple[float, float]]]:
  """The road surface's rows split where side_fade bends, as columns of points left to right. A strip's colour runs
  straight between its vertices, so a row with a vertex only at each road edge took side_fade at the edges alone:
  near the car, where the road is wider than the scene, both ends lie past its sides (fade 0) and the whole row went
  transparent, a black road around the ego (user report 2026-12-12). With vertices at the fade's corners too, the
  road is solid across and fades only at the scene's sides."""
  right_x = SCENE_LEFT + SCENE_WIDTH
  fade_w = SCENE_WIDTH * SIDE_FADE_FRACTION
  corners = (SCENE_LEFT, SCENE_LEFT + fade_w, right_x - fade_w, right_x)
  columns: list[list[tuple[float, float]]] = [[] for _ in range(len(corners) + 2)]
  for sample in samples:
    (left, y), (right, _y) = sample.left, sample.right
    xs = [left, *(min(max(x, left), right) for x in corners), right]
    for column, x in zip(columns, xs, strict=True):
      column.append((x, y))
  return columns


def road_alpha(forward_m: float) -> float:
  """The road is solid out to FAR_FADE_FROM_M and fades out over its far end, at SCENE_FAR_M."""
  return far_fade(forward_m, SCENE_FAR_M)


@dataclass(frozen=True, slots=True)
class LaneSegment:
  """A piece of line; each sample is further multiplied by distance_fade(sample.forward_m) when drawn."""
  samples: list[StripSample]
  alpha: float


def lane_segments(points: tuple[ModelPathPoint, ...], style: str, shift_m: float = 0.0,
                  travel_m: float = 0.0) -> list[LaneSegment]:
  """A solid line is one ribbon to SCENE_FAR_M; a dashed line is 4 m dashes every 12 m, fixed to the road: after
  driving travel_m metres they have moved travel_m toward the car (like the carrot web 3D view's dashes)."""
  shifted = tuple(ModelPathPoint(p.forward_m, p.lateral_m + shift_m) for p in points) if shift_m else points
  if style not in ("dashed", "dash", "broken"):
    samples = ribbon(shifted, ROAD_NEAR_M, SCENE_FAR_M, LANE_WIDTH_SOLID_M * 0.5, step_floor=0.5, step_scale=0.04)
    return [LaneSegment(samples, 1.0)] if samples else []
  out: list[LaneSegment] = []
  phase = travel_m % LANE_DASH_PERIOD_M
  start = math.floor((ROAD_NEAR_M + phase - LANE_DASH_LENGTH_M) / LANE_DASH_PERIOD_M) * LANE_DASH_PERIOD_M - phase
  while start < SCENE_FAR_M:
    a, b = max(start, ROAD_NEAR_M), min(start + LANE_DASH_LENGTH_M, SCENE_FAR_M)
    if b - a > 0.05 and distance_fade(a) > 0.0:
      samples = ribbon(shifted, a, b, LANE_WIDTH_DASHED_M * 0.5)
      if samples:
        out.append(LaneSegment(samples, 1.0))
    start += LANE_DASH_PERIOD_M
  return out


def road_edge_segments(points: tuple[ModelPathPoint, ...]) -> list[LaneSegment]:
  samples = ribbon(points, ROAD_NEAR_M, SCENE_FAR_M, ROAD_EDGE_WIDTH_M * 0.5, step_floor=0.5, step_scale=0.04)
  return [LaneSegment(samples, ROAD_EDGE_ALPHA)] if samples else []


def path_ribbon(model_path: tuple[ModelPathPoint, ...]) -> list[StripSample]:
  if len(model_path) < 2:
    return []
  out = []
  x = PATH_NEAR_M
  while x <= PATH_FAR_M + 1e-6:
    lat = lateral_at(model_path, x)
    if lat is None:
      return []
    depth = scene_depth(x)
    out.append(StripSample(project_depth(lat - PATH_HALF_WIDTH_M, depth), project_depth(lat + PATH_HALF_WIDTH_M, depth), x))
    x += max(0.3, x * 0.04)
  return out


def path_alpha(forward_m: float) -> float:
  """Accent gradient along the path: 55 % at the car, 14 % at 70 % of its length, gone at the end."""
  t = max(0.0, min(1.0, (forward_m - PATH_NEAR_M) / (PATH_FAR_M - PATH_NEAR_M)))
  return 0.55 + (0.14 - 0.55) * t / 0.7 if t < 0.7 else 0.14 * (1.0 - (t - 0.7) / 0.3)


# --- vehicles ------------------------------------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class SceneCar:
  lateral_m: float
  forward_m: float
  depth: float
  lead: bool = False
  oncoming: bool = False
  blindspot: bool = False
  opacity: float = 1.0
  glow: float = 0.0
  key: str = ""
  kind: str = "car"
  heading_deg: float = 0.0   # its body turned from parallel to us, nose to the left positive (road_heading_deg)


@dataclass(frozen=True, slots=True)
class CarBox:
  center_x: float
  ground_y: float
  width: float
  height: float
  scale: float


def car_box(lateral_m: float, depth: float, kind: str = "car", scale: float | None = None) -> CarBox:
  """A road user's box on screen, drawn at VEHICLE_SCALE (pass EGO_SPRITE_SCALE for the ego)."""
  k = FOCAL / depth
  x, y = project_depth(lateral_m, depth)
  width, height = KIND_SIZE_M.get(kind, KIND_SIZE_M["car"])
  s = VEHICLE_SCALE if scale is None else scale
  return CarBox(x, y, width * k * s, height * k * s, k)


def lead_one(state: ClusterUiState) -> DetectedVehicle | None:
  for vehicle in state.detected_vehicles:
    if vehicle.label == "L1" and vehicle.longitudinal_m > 0.0:
      return vehicle
  return None


def lead_is_radar(vehicle: DetectedVehicle) -> bool:
  """radarState.leadOne carries a radar track id when the radar sees it; a vision-only lead has none."""
  return vehicle.radar_track_id is not None and vehicle.radar_track_id >= 0


@dataclass(frozen=True, slots=True)
class CarCandidate:
  key: str
  forward_m: float
  lateral_m: float
  speed_mps: float
  lead: bool = False
  blindspot: bool = False
  kind: str = "car"
  confirmed: bool = True    # False: a radar track the camera does not cover, drawn after RADAR_HOLD_S
  zone: bool = False        # a stand-in for a car the blind-spot zone reports
  seen: bool = False        # the Jetson sees him in the picture: drawn also when he stands still
  faces: int = 0            # and says that he goes our way (1) or comes toward us (-1); 0: his speed tells


def camera_kind_at(objects, forward_m: float, lateral_m: float) -> tuple[int, str] | None:
  """(index, kind) of the camera object nearest (forward_m, lateral_m) within the match window, else None."""
  best = None
  for index, obj in enumerate(objects):
    dx, dy = abs(obj.forward_m - forward_m), abs(obj.lateral_m - lateral_m)
    if dx < CAMERA_MATCH_FORWARD_M and dy < CAMERA_MATCH_LATERAL_M and (best is None or dx + dy * 3.0 < best[0]):
      best = (dx + dy * 3.0, index, obj.kind)
  return None if best is None else (best[1], best[2])


def car_candidates(state: ClusterUiState) -> list[CarCandidate]:
  """Every radar track in range with its ground speed, plus the first lead (key "L1"). The track that is the lead
  is left out so the lead is drawn once, at the lead's own position; nothing is filtered by speed here.
  On a GM each takes the class of the camera object at its place (car, truck, moto, ped), and camera objects no
  track matches are added (key "c<id>"). Last come those that only the Jetson has seen, in the road camera's picture
  (key "v<id>"): on a car without such sensors that is everybody but the lead."""
  lead = lead_one(state)
  ego_mps = max(0.0, (state.speed_kph or 0.0) / 3.6)
  tracks = []
  for point in state.radar_points:
    if not 0.0 < point.longitudinal_m < TRACK_MAX_FORWARD_M or abs(point.lateral_m) >= TRACK_MAX_LATERAL_M:
      continue
    if point.absolute_speed_kph is not None:
      speed_mps = point.absolute_speed_kph / 3.6
    elif point.relative_speed_mps is not None:
      speed_mps = ego_mps + point.relative_speed_mps
    else:
      continue
    tracks.append((point, speed_mps))

  lead_index = -1
  if lead is not None:
    best = LEAD_MATCH_SCORE
    for index, (point, _speed) in enumerate(tracks):
      score = abs(point.longitudinal_m - lead.longitudinal_m) + abs(point.lateral_m - lead.lateral_m) * 3.0
      if score < best:
        best, lead_index = score, index

  objects = tuple(getattr(state, "camera_objects", ()) or ())
  matched: set[int] = set()

  def kind_at(forward_m: float, lateral_m: float) -> str | None:
    hit = camera_kind_at(objects, forward_m, lateral_m)
    if hit is None:
      return None
    matched.add(hit[0])
    return hit[1]

  out = []
  for index, (point, speed_mps) in enumerate(tracks):
    if index == lead_index:
      continue
    kind = kind_at(point.longitudinal_m, point.lateral_m)
    blindspot = kind != "ped" and point.longitudinal_m < 8.0 and (
      (state.left_blindspot and point.lateral_m < -1.5) or (state.right_blindspot and point.lateral_m > 1.5))
    # corner radars confirm their own objects; a front-radar track needs the camera or RADAR_HOLD_S
    confirmed = kind is not None or point.source != "liveTracks"
    out.append(CarCandidate(point.label, point.longitudinal_m, point.lateral_m, speed_mps, blindspot=blindspot,
                            kind=kind or "car", confirmed=confirmed))
  if lead is not None:
    speed = lead_speed_kph(lead, state.speed_kph)
    out.append(CarCandidate("L1", lead.longitudinal_m, lead.lateral_m, (speed or 0.0) / 3.6, lead=True,
                            kind=kind_at(lead.longitudinal_m, lead.lateral_m) or "car"))
  for index, obj in enumerate(objects):
    if index in matched or not 0.0 < obj.forward_m < TRACK_MAX_FORWARD_M or abs(obj.lateral_m) >= TRACK_MAX_LATERAL_M:
      continue
    oncoming = obj.oncoming and obj.kind != "ped"
    speed_mps = -CAMERA_ONLY_SPEED_MPS if oncoming else max(CAMERA_ONLY_SPEED_MPS, ego_mps)
    blindspot = obj.kind != "ped" and obj.forward_m < 8.0 and (
      (state.left_blindspot and obj.lateral_m < -1.5) or (state.right_blindspot and obj.lateral_m > 1.5))
    out.append(CarCandidate(f"c{obj.object_id}", obj.forward_m, obj.lateral_m, speed_mps, blindspot=blindspot,
                            kind=obj.kind))
  return out + _seen_candidates(state, out, ego_mps)


def _seen_candidates(state: ClusterUiState, known: list[CarCandidate], ego_mps: float) -> list[CarCandidate]:
  """Whom the Jetson has seen (state.road_marks.others) and no sensor tells of. Its directions are good, its distances are off by a
  tenth: whoever is in line with a known one, and not much farther or nearer, is that one (the best pairs first). In known he is
  marked as seen then, and has the class it saw when the car's camera has not told one."""
  marks = getattr(state, "road_marks", None)
  if marks is None or not marks.others:
    return []
  age = time.monotonic() - marks.others_at
  if not -0.1 < age < SEEN_MAX_S:
    return []
  seen, pairs = [], []
  for one in marks.others:
    forward_m, lateral_m = one.x - SEEN_BUMPER_M + (one.speed - ego_mps) * max(0.0, age), one.y + one.across * max(0.0, age)
    if not 0.0 < forward_m < TRACK_MAX_FORWARD_M or abs(lateral_m) >= TRACK_MAX_LATERAL_M:
      continue
    for i, car in enumerate(known):
      if (car.kind == "ped") != (one.kind == "ped") or abs(car.speed_mps) < STATIONARY_MPS and not car.lead and abs(one.speed) > SEEN_STILL_MPS:
        continue      # (a radar echo that stands still beside the road is nobody who drives)
      aside = abs(lateral_m - car.lateral_m * (forward_m + SEEN_BUMPER_M) / (car.forward_m + SEEN_BUMPER_M)) / (1.3 + 0.015 * forward_m)
      far = abs(forward_m - car.forward_m) / (3.0 + 0.3 * forward_m)
      if aside < 1.0 and far < 1.0:
        pairs.append((aside + far, len(seen), i))
    seen.append((one, forward_m, lateral_m))
  met, told = set(), set()
  for _off, n, i in sorted(pairs):
    if n in met or i in told:
      continue
    met.add(n)
    told.add(i)
    kind = known[i].kind if camera_kind_at(state.camera_objects or (), known[i].forward_m, known[i].lateral_m) else seen[n][0].kind
    # which way he faces his speed tells; where he stands, or nearly, the Jetson sees it
    known[i] = replace(known[i], kind=kind, confirmed=True, seen=True, faces=seen[n][0].faces if abs(known[i].speed_mps) <= ONCOMING_MPS else 0)
  out = []
  for n, (one, forward_m, lateral_m) in enumerate(seen):
    if n in met:
      continue
    blindspot = one.kind != "ped" and forward_m < 8.0 and (
      (state.left_blindspot and lateral_m < -1.5) or (state.right_blindspot and lateral_m > 1.5))
    out.append(CarCandidate(f"v{one.id}", forward_m, lateral_m, one.speed, blindspot=blindspot, kind=one.kind, seen=True, faces=one.faces))
  return out


def beside_us(state: ClusterUiState) -> tuple[bool, bool]:
  """Whether somebody drives in the lane right beside us, left and right: seen through our windows by the driver camera (tools/jetlink/hud_sides.py)"""
  marks = getattr(state, "road_marks", None)
  return marks.beside if marks is not None and 0.0 <= time.monotonic() - marks.beside_at < BESIDE_MAX_S else (False, False)


def scene_cars(state: ClusterUiState) -> list[SceneCar]:
  """One frame on its own (no smoothing): moving tracks and the lead, far to near. Stationary returns left out."""
  cars = [SceneCar(c.lateral_m, c.forward_m, car_depth(c.forward_m, c.lateral_m), lead=c.lead,
                   oncoming=(c.faces < 0 if c.faces else c.speed_mps < 0.0) and not c.lead, blindspot=c.blindspot, kind=c.kind)
          for c in car_candidates(state) if c.lead or c.seen or abs(c.speed_mps) >= STATIONARY_MPS]
  cars.sort(key=lambda car: car.depth, reverse=True)
  return cars


# --- smoothing over time -------------------------------------------------------------------------------------------
# The model and the radar update at 20 Hz with centimetre-to-decimetre noise; drawn raw, lines shimmer and boxes
# twitch. The filters are the carrot web 3D view's (web/src/features/drive/contents/traverse_live lanes.js
# LaneFilter and tracker.js Tracker): each line on a fixed forward grid eased toward the newest model line, slower far
# away; each vehicle eased by track, faded in over 0.5 s and out over 0.8 s on a smoothstep, coasting forward at its
# fitted speed while it fades, and handed over to a new sensor id instead of blinking out and back in.
LINE_GRID_M = tuple([float(x) for x in range(20)] + [20.0 + 2.5 * i for i in range(33)])
LINE_TAU_NEAR_S = 0.20
LINE_TAU_FAR_S = 0.75          # reached at LINE_TAU_FAR_AT_M and beyond
LINE_TAU_FAR_AT_M = 80.0
LINE_FADE_TAU_S = 0.4          # visibility eases like the web view's line probability
LINE_SNAP_M = 1.2              # measured at 5 m: a different line took this place
LINE_SNAP_AT_M = 5.0
CAR_TAU_FORWARD_S = 0.16
CAR_TAU_LATERAL_S = 0.28
CAR_TAU_SPEED_S = 0.3
CAR_FADE_IN_S = 0.5
CAR_FADE_OUT_S = 0.8
COAST_WINDOW_S = 0.6
# The lead may hop between the radar and the camera estimate of the same car (tens of metres apart far away):
# it glides there instead of jumping.
LEAD_SNAP_FORWARD_M = 60.0
LEAD_SNAP_LATERAL_M = 4.0
MOVING_SHOW_MPS = 2.5
MOVING_HIDE_MPS = 1.2
ONCOMING_MPS = 1.0
GLOW_FADE_S = 0.35
# The ego's lamps (layout 2/3's Traverse picture): left, high stop lamp, right, 0..1 of the brake-lit glow
# The Traverse flasher (0x106's phase bits over 30 drives; obd_control flashes the same): ~80 a minute. The lever's
# left/rightBlinker are steady while it is on, so the HUD keeps this rhythm itself from the moment a signal comes on.
FLASH_ON_S = 0.40
FLASH_OFF_S = 0.35
EGO_LAMP_FADE_S = 0.05      # LED lamps: on and off almost at once
BRAKE_PEDAL_LIT = 0.02      # a car that does not report its brake lamp: lit when the pedal is pressed at all
# A car in a blind-spot zone (GM 0x142 gives no distance, only lit and the closing speed): it is drawn in the next
# lane, coming up from behind at its closing speed, beside us without one, and falling back when we pass it; a car
# the radar or camera had there is carried into the zone and out of it again (see Layout2Smoother._bsm_candidates).
BSM_BACK_M = -4.5           # a car coming up from behind enters here (below the scene's bottom edge)
BSM_FRONT_M = 2.5           # the zone's front: by our front door
BSM_BESIDE_M = 0.5          # a lit zone without a speed: right beside us
BSM_BESIDE_TAU_S = 1.2
BSM_COVER_FORWARD_M = 12.0  # a tracked car in that lane nearer than this is the zone's car: no stand-in
BSM_TAKEOVER_FORWARD_M = 9.0  # a zone car and a tracked car this far apart are the same car
BSM_TAKEOVER_LATERAL_M = 2.2
UNSEEN_VIS = 0.2             # a tracked car that is drawn no stronger than this has not been seen on the panel yet
BSM_LANE_M = 3.5            # the next lane's centre when no lane line is seen
ACCEL_TAU_S = 0.2
ALERT_FADE_IN_S = 0.18
ALERT_FADE_OUT_S = 0.3
RESET_GAP_S = 1.0


def ease(dt: float, tau: float) -> float:
  """Fraction of the way to the target after dt with time constant tau (exponential smoothing)."""
  if dt <= 0.0:
    return 0.0
  return 1.0 if tau <= 0.0 else 1.0 - math.exp(-dt / tau)


def approach(value: float, target: float, dt: float, seconds: float) -> float:
  """Linear fade toward target, covering 0..1 in `seconds`."""
  if seconds <= 0.0:
    return target
  step = max(0.0, dt) / seconds
  return min(target, value + step) if target > value else max(target, value - step)


def line_on_grid(points: tuple[ModelPathPoint, ...]) -> list[float] | None:
  """[lateral_at(points, x) for x in LINE_GRID_M], walked once. lateral_at takes the first point at or past x; for a
  rising x that point never moves back (whatever order the points are in), so the walk goes on from the last one
  instead of starting over at every grid distance (~4% of a comma 4 HUD frame, 2026-12-21). Same arithmetic."""
  if not points:
    return None
  fs = [p.forward_m for p in points]
  ls = [p.lateral_m for p in points]
  n = len(fs)
  first_f = fs[0]
  first, last = ls[0] + 0.0, ls[-1] + 0.0   # lateral_at adds its shift, 0.0 here (which turns -0.0 into 0.0)
  out = []
  j = 1
  for x in LINE_GRID_M:
    if x <= first_f:
      out.append(first)
      continue
    while j < n and not fs[j] >= x:
      j += 1
    if j >= n:
      out.append(last)
      continue
    a_f, a_l = fs[j - 1], ls[j - 1]
    span = fs[j] - a_f
    t = 0.0 if span <= 1e-6 else (x - a_f) / span
    out.append(a_l + (ls[j] - a_l) * t + 0.0)
  return out


def grid_points(lateral: list[float]) -> tuple[ModelPathPoint, ...]:
  return tuple(ModelPathPoint(x, y) for x, y in zip(LINE_GRID_M, lateral, strict=True))


@dataclass
class SmoothLine:
  lateral: list[float]
  opacity: float
  style: str = "solid"
  present: bool = True


# Road users at their own angle (user request 2026-12-15; they were all drawn square to us). A car follows the road:
# its heading is the direction of the lane line nearest it, where it is, plus its own sideways speed across the lanes
# (a lane change) over its speed along the road. It is drawn in the scene's squashed depth, where a slope is 1/Z_SCALE
# as steep, as the lines are drawn. Turned past HEADING_MAX_DEG it is drawn at that (the frames reach 32 deg around
# the view).
HEADING_TAU_S = 0.35
HEADING_LANE_TAU_S = 0.5
HEADING_LANE_DEADBAND_MPS = 0.15   # slower sideways motion is the radar's wobble, not a lane change
HEADING_LANE_MAX_MPS = 2.5
HEADING_LANE_MIN_SPEED_MPS = 3.0   # slower along the road, its sideways motion is not made an angle
HEADING_LANE_JUMP_M = 1.0          # a sideways step this big in one update: another line or a new track
HEADING_SLOPE_SPAN_M = 5.0         # a line's direction is measured over +- this
HEADING_LINE_MIN_OPACITY = 0.3
HEADING_MAX_DEG = 30.0
HEADING_REF_LINES = ("L1", "R1", "L2", "R2", "EL", "ER")


def line_lateral_at(lateral: list[float], forward_m: float) -> float:
  """A line's lateral at forward_m on LINE_GRID_M, clamped to its ends."""
  f = max(LINE_GRID_M[0], min(LINE_GRID_M[-1], forward_m))
  i = max(1, min(len(LINE_GRID_M) - 1, bisect.bisect_left(LINE_GRID_M, f)))
  x0, x1 = LINE_GRID_M[i - 1], LINE_GRID_M[i]
  return lateral[i - 1] + (lateral[i] - lateral[i - 1]) * (f - x0) / (x1 - x0)


def line_slope_at(lateral: list[float], forward_m: float) -> float:
  """d lateral / d forward of a line around forward_m (over +-HEADING_SLOPE_SPAN_M, inside the grid)."""
  lo = max(LINE_GRID_M[0], min(LINE_GRID_M[-1] - 2.0 * HEADING_SLOPE_SPAN_M, forward_m - HEADING_SLOPE_SPAN_M))
  hi = lo + 2.0 * HEADING_SLOPE_SPAN_M
  return (line_lateral_at(lateral, hi) - line_lateral_at(lateral, lo)) / (hi - lo)


def road_heading_deg(slope: float, lane_rate_mps: float, speed_mps: float, oncoming: bool) -> float:
  """A road user's drawn heading, degrees, nose to the left positive (scene lateral is right positive): along the
  road (slope: d lateral / d forward) the way it drives, its sideways speed across the lanes added over its speed
  along the road, then squashed by Z_SCALE in depth. An oncoming one is measured from facing us."""
  along = abs(speed_mps)
  side = 0.0
  if along >= HEADING_LANE_MIN_SPEED_MPS:
    rate = max(-HEADING_LANE_MAX_MPS, min(HEADING_LANE_MAX_MPS, lane_rate_mps))
    if abs(rate) > HEADING_LANE_DEADBAND_MPS:
      side = (rate - math.copysign(HEADING_LANE_DEADBAND_MPS, rate)) / along
  sign = -1.0 if oncoming else 1.0
  nx, nz = sign * slope + side, sign * Z_SCALE  # its direction of travel in the scene (lateral, squashed depth)
  heading = math.degrees(math.atan2(nx, -nz) if oncoming else math.atan2(-nx, nz))
  return max(-HEADING_MAX_DEG, min(HEADING_MAX_DEG, heading))


@dataclass
class SmoothCar:
  forward: float
  lateral: float
  speed: float
  vis: float               # 0..1, linear in time; drawn through a smoothstep
  moving: bool
  oncoming: bool
  glow: float
  lead: bool
  uid: int = 0
  present: bool = True
  last_t: float = 0.0
  coast: float | None = None
  hist: list = None        # (t, forward) of the last COAST_WINDOW_S while seen
  kind: str = "car"        # drawn as; kind_cand must hold KIND_HOLD_S before it replaces kind
  kind_cand: str = "car"
  kind_since: float = 0.0
  round_t: float = 0.0     # when he last went the way he is drawn
  born: float = 0.0        # when this track started; an unconfirmed one fades in only after RADAR_HOLD_S
  confirmed: bool = True
  zone: bool = False       # has been a blind-spot stand-in: links to a tracked car across BSM_TAKEOVER_FORWARD_M
  heading: float = 0.0     # drawn heading, degrees (road_heading_deg), smoothed
  lane_key: str = ""       # the lane line its sideways place is measured from, and that place (lateral - line)
  lane_rel: float | None = None
  lane_rate: float = 0.0   # its sideways speed across the lanes, m/s, smoothed

  @property
  def opacity(self) -> float:
    v = max(0.0, min(1.0, self.vis))
    return v * v * (3.0 - 2.0 * v)


def coast_speed(hist) -> float:
  """Forward speed (m/s, relative to us) fitted to a track's last positions, for coasting while it fades
  (tracker.js coastV): 0 without at least 4 samples over 0.25 s."""
  if not hist or len(hist) < 4 or hist[-1][0] - hist[0][0] < 0.25:
    return 0.0
  t0 = hist[0][0]
  n = len(hist)
  st = sum(t - t0 for t, _ in hist)
  sx = sum(x for _, x in hist)
  stt = sum((t - t0) ** 2 for t, _ in hist)
  stx = sum((t - t0) * x for t, x in hist)
  den = n * stt - st * st
  if abs(den) < 1e-9:
    return 0.0
  return max(-35.0, min(35.0, (n * stx - st * sx) / den))


@dataclass
class SmoothAlert:
  alert: object
  opacity: float
  present: bool = True


@dataclass(frozen=True, slots=True)
class LeadView:
  forward_m: float
  lateral_m: float
  speed_kph: float | None
  radar: bool
  opacity: float


@dataclass(frozen=True, slots=True)
class Layout2View:
  lanes: tuple[tuple[tuple[ModelPathPoint, ...], str, float], ...] = ()
  edges: tuple[tuple[tuple[ModelPathPoint, ...], float], ...] = ()
  left_edge: tuple[ModelPathPoint, ...] = ()
  right_edge: tuple[ModelPathPoint, ...] = ()
  path: tuple[ModelPathPoint, ...] = ()
  path_opacity: float = 0.0
  cars: tuple[SceneCar, ...] = ()
  lead: LeadView | None = None
  accel_mps2: float = 0.0
  alert: object | None = None
  alert_opacity: float = 0.0
  travel_m: float = 0.0
  turn_progress: float | None = None
  ego_lamps: tuple[float, float, float] = (0.0, 0.0, 0.0)  # left, high stop, right: 0 off .. 1 brake-lit
  ego_turns: tuple[float, float] = (0.0, 0.0)  # left, right: its turn signals alone, for a car that has them apart


def lane_keys(lanes) -> dict[str, tuple[tuple[ModelPathPoint, ...], str]]:
  """Visible lane lines keyed by their place around the car at 10 m: L1 nearest on the left, R1 on the right..."""
  placed = []
  for lane in lanes:
    if lane.visible and lane.model_points:
      lat = lateral_at(lane.model_points, 10.0)
      if lat is not None:
        placed.append((lat, lane.model_points, lane.style))
  left = sorted((p for p in placed if p[0] < 0.0), key=lambda p: -p[0])
  right = sorted((p for p in placed if p[0] >= 0.0), key=lambda p: p[0])
  out = {f"L{i + 1}": (pts, style) for i, (_lat, pts, style) in enumerate(left)}
  out.update({f"R{i + 1}": (pts, style) for i, (_lat, pts, style) in enumerate(right)})
  return out


def turn_signals(state: ClusterUiState) -> tuple[bool, bool]:
  """(left, right) turn signal on: the lever or the turn lamps the OBD dongle flashes (obd_control's hold; cluster_live
  folds them into left/right_signal), both for the hazards."""
  hazard = bool(getattr(state, "hazard_lights", False))
  return bool(state.left_signal) or hazard, bool(state.right_signal) or hazard


class TurnFlasher:
  """Whether each side's turn lamps are lit now, as the car flashes them. One flasher for both sides, as the car's: from
  the moment a signal comes on, the first flash lit at once, in the Traverse's rhythm. A side the OBD dongle flashes
  (state.obd_turn) is lit exactly when the dongle has it lit (state.obd_turn_lit): its own ON and OFF go out over
  Bluetooth, not on this clock. So are both for the board's reversing hazards (obd_turn "hazard")."""

  def __init__(self) -> None:
    self.since: float | None = None

  def update(self, state: ClusterUiState, now: float) -> tuple[bool, bool]:
    signals = turn_signals(state)
    if not any(signals):
      self.since = None
      return False, False
    if self.since is None:
      self.since = now
    lit = (now - self.since) % (FLASH_ON_S + FLASH_OFF_S) < FLASH_ON_S
    obd = getattr(state, "obd_turn", None)
    obd_lit = bool(getattr(state, "obd_turn_lit", False))
    return (signals[0] and (obd_lit if obd in ("left", "hazard") else lit),
            signals[1] and (obd_lit if obd in ("right", "hazard") else lit))


class Layout2Smoother:
  """Display-only easing for layout 2; call update() once per drawn frame with a monotonic time in seconds."""

  def __init__(self) -> None:
    self.last_t: float | None = None
    self.lines: dict[str, SmoothLine] = {}
    self.cars: dict[str, SmoothCar] = {}
    self.alias: dict[str, str] = {}
    self.uid = 0
    self.now = 0.0
    self.accel = 0.0
    self.alert: SmoothAlert | None = None
    self.lead_radar = False
    self.travel_m = 0.0
    self.turn_key: tuple | None = None
    self.turn_start_m = 0.0
    self.turn_progress = 0.0
    self.ego_lamps = [0.0, 0.0, 0.0]
    self.ego_turns = [0.0, 0.0]
    self.flasher = TurnFlasher()
    self.zone_forward: list[float | None] = [None, None]  # the blind-spot stand-in's place, left and right
    self.zone_key = ["", ""]                               # its key: a new one for every car the zone reports
    self.zone_count = 0

  def update(self, state: ClusterUiState, now: float, scene: bool = True, by_hand: bool = False) -> Layout2View:
    """scene: False when somebody else follows the lines and the cars (the FFSD cluster's road): only how much is seen of our way then.
    by_hand: our way is seen while the driver drives, too."""
    dt = 0.0 if self.last_t is None else now - self.last_t
    snap = self.last_t is None or dt < 0.0 or dt > RESET_GAP_S
    if snap:
      self.lines.clear()
      self.cars.clear()
      self.alias.clear()
      self.alert = None
      self.zone_forward = [None, None]
      dt = 0.0
    self.last_t = now
    self.now = now
    self.travel_m += max(0.0, float(state.speed_kph or 0.0)) / 3.6 * min(dt, 0.2)

    _chip, engaged = status_chip(state)
    targets = {}
    if scene:
      targets = {key: (pts, style) for key, (pts, style) in lane_keys(state.lanes).items()}
      targets["EL"] = (state.left_road_edge_points, "solid")
      targets["ER"] = (state.right_road_edge_points, "solid")
    targets["P"] = (state.model_path if (engaged or by_hand) and len(state.model_path) >= 2 else (), "solid")
    self._update_lines(targets, dt, snap)
    lead = lead_one(state)
    if lead is not None:
      self.lead_radar = lead_is_radar(lead)
    if scene:
      candidates = car_candidates(state)
      self._update_cars(candidates + self._bsm_candidates(state, candidates, dt), dt, snap)
      self._update_headings(dt, snap)
    elif self.cars:
      self.cars.clear()
      self.alias.clear()
    self._update_ego_lamps(state, dt, snap)
    self.accel += (float(state.accel_mps2 or 0.0) - self.accel) * (1.0 if snap else ease(dt, ACCEL_TAU_S))
    self._update_alert(getattr(state, "alert", None), dt, snap)
    self._update_turn(getattr(state, "route_guidance", None), dt, snap)
    return self._view()

  def _update_ego_lamps(self, state: ClusterUiState, dt: float, snap: bool) -> None:
    """The ego's lamps as the car lights them: brake from the car's own brake lamp (the pedal, or openpilot braking,
    lights it), the red North American turn signals flashing on their side (both for the hazards) whatever the brake
    does, and the high stop lamp with the brake only."""
    brake_lights = getattr(state, "brake_lights", None)
    brake = bool(brake_lights) if brake_lights is not None else float(state.brake or 0.0) > BRAKE_PEDAL_LIT
    signals = turn_signals(state)
    flash = self.flasher.update(state, self.now)
    side = [1.0 if (lit if signal else brake) else 0.0 for signal, lit in zip(signals, flash, strict=True)]
    turns = [1.0 if signal and lit else 0.0 for signal, lit in zip(signals, flash, strict=True)]
    for levels, targets in ((self.ego_lamps, (side[0], 1.0 if brake else 0.0, side[1])), (self.ego_turns, turns)):
      for i, target in enumerate(targets):
        levels[i] = target if snap else approach(levels[i], target, dt, EGO_LAMP_FADE_S)

  def _next_lane_lateral(self, sign: float, lane_width_m: float) -> float:
    """The next lane's centre on one side (-1 left, +1 right) by us, from the lane lines when they are seen."""
    i = LINE_GRID_M.index(3.0)
    left, right = self.lines.get("L1"), self.lines.get("R1")
    width = lane_width_m if lane_width_m and 2.5 <= lane_width_m <= 5.0 else BSM_LANE_M
    if left is not None and right is not None and left.present and right.present:
      width = max(2.5, min(5.0, right.lateral[i] - left.lateral[i]))
    line = left if sign < 0.0 else right
    if line is not None and line.present:
      return line.lateral[i] + sign * width * 0.5
    return sign * width

  def _is_him(self, c: CarCandidate, stand: SmoothCar | None) -> bool:
    """Whether this one is whom a stand-in stands for. Is it drawn already? What the radar says stands still hides nobody whom we see through our
    windows, nor does one that it has only begun to tell of, unless that is where the stand-in is: there it goes on as this one, at once
    (_update_cars, whose rules for that these are), as if it had not been told of before."""
    key = self.alias.get(c.key, c.key)
    known = self.cars.get(key)
    if c.lead:
      return True
    if not c.seen and abs(c.speed_mps) < (MOVING_HIDE_MPS if known is not None and known.moving else MOVING_SHOW_MPS):
      return False
    if (stand is not None and known is not stand and KIND_FAMILY.get(stand.kind) == KIND_FAMILY.get(c.kind) and not stand.lead
        and abs(stand.forward - c.forward_m) < BSM_TAKEOVER_FORWARD_M and abs(stand.lateral - c.lateral_m) < BSM_TAKEOVER_LATERAL_M
        and (known is None or known.vis <= UNSEEN_VIS)):
      if known is not None:
        del self.cars[key]
        self.alias = {a: b for a, b in self.alias.items() if b != key}
      return True
    return c.confirmed or known is not None and known.confirmed

  def _bsm_candidates(self, state: ClusterUiState, candidates: list[CarCandidate], dt: float) -> list[CarCandidate]:
    """A stand-in car for each lit blind-spot zone, and for who is seen beside us through our windows (beside_us), that no
    tracked car covers. It starts where a tracked car on that
    side was last (we are passing it), else at BSM_BACK_M when it comes up from behind, else beside us; it moves at
    the zone's closing speed. When a tracked car takes the place (it overtook us) or the zone goes dark, the stand-in
    stops: the smoother coasts it on and a tracked car near it takes it over (BSM_TAKEOVER_*)."""
    ego_mps = max(0.0, float(state.speed_kph or 0.0) / 3.6)
    out = []
    zones = ((state.left_blindspot, getattr(state, "left_blindspot_state", "none"),
              float(getattr(state, "left_blindspot_kph", 0.0) or 0.0)),
             (state.right_blindspot, getattr(state, "right_blindspot_state", "none"),
              float(getattr(state, "right_blindspot_kph", 0.0) or 0.0)))
    window = beside_us(state)
    for index, (lamp, zone_state, kph) in enumerate(zones):
      sign, lit = -1.0 if index == 0 else 1.0, lamp or window[index]
      cover = BESIDE_COVER_FORWARD_M if window[index] else BSM_COVER_FORWARD_M
      stand = self.cars.get(self.zone_key[index]) if self.zone_forward[index] is not None else None
      if not lit or any(not c.zone and c.kind != "ped" and 1.6 < sign * c.lateral_m < 6.0 and -8.0 < c.forward_m < cover
                        and (not window[index] or self._is_him(c, stand)) for c in candidates):
        self.zone_forward[index] = None
        continue
      lateral = self._next_lane_lateral(sign, float(state.lane_width_m or 0.0))
      speed = kph / 3.6 if zone_state in ("approaching", "receding") else 0.0
      forward = self.zone_forward[index]
      if forward is None:
        self.zone_count += 1
        self.zone_key[index] = f"z{'LR'[index]}{self.zone_count}"
        passing = [car.forward for car in self.cars.values()
                   if 1.6 < sign * car.lateral < 6.0 and -8.0 < car.forward < cover and not car.lead]
        if passing:
          forward = min(passing, key=abs)
        elif zone_state == "approaching":
          forward = BSM_BACK_M
        elif zone_state == "receding":
          forward = BSM_FRONT_M
        else:
          forward = BSM_BESIDE_M
      start = forward
      if zone_state in ("approaching", "receding", "leaving"):
        forward += speed * dt
      else:
        forward += (BSM_BESIDE_M - forward) * ease(dt, BSM_BESIDE_TAU_S)
      # never past the zone's front by itself (a tracked car takes it on), nor behind where it enters
      forward = max(BSM_BACK_M, min(max(BSM_FRONT_M, start), forward))
      self.zone_forward[index] = forward
      # shown whatever our speed (a car beside us at a light too): never slower than a moving car
      ground = max(MOVING_SHOW_MPS * 1.5, ego_mps + speed)
      out.append(CarCandidate(self.zone_key[index], forward, lateral, ground, blindspot=bool(lamp), zone=True))
    return out

  def _update_turn(self, guidance, dt: float, snap: bool) -> None:
    """How far along the way to the next maneuver we are, from the distance it had when it was first announced."""
    if not guidance_visible(guidance):
      self.turn_key = None
      return
    key = (guidance.turn_info, guidance.main_text)
    if key != self.turn_key or guidance.turn_distance_m > self.turn_start_m + 50.0:
      self.turn_key, self.turn_start_m = key, float(guidance.turn_distance_m)
      self.turn_progress = 0.0
    target = 1.0 - guidance.turn_distance_m / max(1.0, self.turn_start_m)
    target = max(0.0, min(1.0, target))
    self.turn_progress += (target - self.turn_progress) * (1.0 if snap else ease(dt, 0.3))

  def _update_lines(self, targets, dt: float, snap: bool) -> None:
    i5 = LINE_GRID_M.index(LINE_SNAP_AT_M)
    eases = None   # each grid distance's easing this frame: the same for every line, worked out once
    for key, (points, style) in targets.items():
      grid = line_on_grid(points)
      line = self.lines.get(key)
      if grid is None:
        if line is not None:
          line.present = False
        continue
      if line is None or not line.present and line.opacity <= 0.0 or abs(grid[i5] - line.lateral[i5]) > LINE_SNAP_M:
        # New, fully faded, or a different line taking this place (a lane change): start from the new line.
        fresh = SmoothLine(grid, 1.0 if snap else (line.opacity if line is not None and line.present else 0.0), style)
        self.lines[key] = fresh
        continue
      if eases is None:
        eases = [ease(dt, LINE_TAU_NEAR_S + (LINE_TAU_FAR_S - LINE_TAU_NEAR_S) * min(1.0, max(0.0, x) / LINE_TAU_FAR_AT_M))
                 for x in LINE_GRID_M]
      lateral = line.lateral
      for i, e in enumerate(eases):
        lateral[i] += (grid[i] - lateral[i]) * e
      line.style, line.present = style, True
    for key, line in list(self.lines.items()):
      if key not in targets:
        line.present = False
      line.opacity += ((1.0 if line.present else 0.0) - line.opacity) * ease(dt, LINE_FADE_TAU_S)
      if not line.present and line.opacity < 0.02:
        del self.lines[key]

  def _update_cars(self, candidates: list[CarCandidate], dt: float, snap: bool) -> None:
    now, seen = self.now, set()
    told = {self.alias.get(c.key, c.key) for c in candidates if c.zone}
    for c in candidates:
      k = self.alias.get(c.key, c.key)
      car = self.cars.get(k)
      if car is not None:
        far_x = max(4.0, 0.15 * abs(c.forward_m)) if not c.lead else LEAD_SNAP_FORWARD_M
        far_y = 1.5 + 0.02 * abs(c.forward_m) if not c.lead else LEAD_SNAP_LATERAL_M
        if car.zone:       # it was a stand-in, whose place was a guess: it goes over to the tracked car's from as far as that may take it over
          far_x, far_y = max(far_x, BSM_TAKEOVER_FORWARD_M), max(far_y, BSM_TAKEOVER_LATERAL_M)
        if abs(car.forward - c.forward_m) > far_x or abs(car.lateral - c.lateral_m) > far_y:
          # the sensor re-used this id for something else: the old car fades where it is, a new one starts
          self.cars[f"old{car.uid}"] = car
          del self.cars[k]
          self.alias = {a: b for a, b in self.alias.items() if b != k}
          k, car = c.key, None
      if car is None:
        # a car the sensor just gave a new id (or radar <-> camera): take over the nearby fading track
        best = None
        for kk, o in self.cars.items():
          if kk in seen or kk in told or o.last_t >= now or o.lead != c.lead:
            continue  # nor of one beside us who is still there
          if not c.lead and KIND_FAMILY.get(o.kind) != KIND_FAMILY.get(c.kind):
            continue  # a person never takes over a car's fading track
          dx, dy = abs(o.forward - c.forward_m), abs(o.lateral - c.lateral_m)
          if c.zone or o.zone:  # a blind-spot stand-in and a tracked car: the zone has no distance, link wide
            near = dx < BSM_TAKEOVER_FORWARD_M and dy < BSM_TAKEOVER_LATERAL_M
          else:
            near = dx < max(3.0, 0.12 * abs(c.forward_m)) and dy < 1.3
          if near and (best is None or dx + dy < best[0]):
            best = (dx + dy, kk)
        if best is not None:
          k = best[1]
          self.alias[c.key] = k
          car = self.cars[k]
          car.hist = []
      fast = abs(c.speed_mps)
      if car is None:
        self.uid += 1
        moving = c.lead or c.seen or fast >= MOVING_SHOW_MPS
        car = SmoothCar(c.forward_m, c.lateral_m, c.speed_mps, 1.0 if snap and moving else 0.0, moving,
                        (c.faces < 0 if c.faces else c.speed_mps < -ONCOMING_MPS) and not c.lead, 1.0 if c.blindspot else 0.0, c.lead, uid=self.uid,
                        hist=[], kind=c.kind, kind_cand=c.kind, kind_since=now, born=now, round_t=now,
                        confirmed=c.confirmed or c.lead)
        if not car.confirmed:
          car.vis = 0.0
      else:
        car.forward += (c.forward_m - car.forward) * ease(dt, CAR_TAU_FORWARD_S)
        car.lateral += (c.lateral_m - car.lateral) * ease(dt, CAR_TAU_LATERAL_S)
        car.speed += (c.speed_mps - car.speed) * ease(dt, CAR_TAU_SPEED_S)
        car.moving = c.lead or c.seen or fast >= (MOVING_HIDE_MPS if car.moving else MOVING_SHOW_MPS)
        if c.faces and not c.lead:
          if (c.faces < 0) == car.oncoming:
            car.round_t = now
          elif now - car.round_t > SEEN_ROUND_S or car.vis <= 0.0:
            car.oncoming = c.faces < 0
        else:
          car.round_t = now
          if abs(c.speed_mps) > ONCOMING_MPS:
            car.oncoming = c.speed_mps < 0.0 and not c.lead
        car.glow = approach(car.glow, 1.0 if c.blindspot else 0.0, dt, GLOW_FADE_S)
        if c.kind != car.kind_cand:
          car.kind_cand, car.kind_since = c.kind, now
        if car.kind_cand != car.kind and now - car.kind_since >= KIND_HOLD_S:
          car.kind = car.kind_cand
      if c.confirmed or c.lead or now - car.born >= RADAR_HOLD_S:
        car.confirmed = True
      car.zone = car.zone or c.zone
      car.lead, car.present, car.last_t, car.coast = c.lead, True, now, None
      car.hist = [h for h in (car.hist or []) if now - h[0] <= COAST_WINDOW_S] + [(now, c.forward_m)]
      self.cars[k] = car
      seen.add(k)
    for key, car in list(self.cars.items()):
      if key in seen and car.moving:
        if car.confirmed:  # an unconfirmed radar track waits RADAR_HOLD_S
          car.vis = min(1.0, car.vis + dt / CAR_FADE_IN_S)
        continue
      if key not in seen:
        car.present = False
        if car.coast is None:
          car.coast = coast_speed(car.hist)
        car.forward += car.coast * dt  # keeps going the way it went; never sideways
      car.vis = max(0.0, car.vis - dt / CAR_FADE_OUT_S)
      if key not in seen and car.vis <= 0.0:
        del self.cars[key]
    self.alias = {a: b for a, b in self.alias.items() if b in self.cars}

  def _road_at(self, forward_m: float, lateral_m: float) -> tuple[str, float | None, float]:
    """(key, place, slope) for a car at its distance: the road's direction (slope) from the shown lane line or road
    edge nearest it, and its sideways place from one line every car measures from, the first of HEADING_REF_LINES
    shown (a car at its lane's middle is as near one of its lines as the other: measured from the nearest, it would
    swap lines and lose its speed across). Our own path's slope, with no place, when no line shows; ("", None, 0)
    with neither."""
    shown = {key: line for key, line in self.lines.items()
             if key != "P" and line.present and line.opacity >= HEADING_LINE_MIN_OPACITY}
    if shown:
      near = min(shown.values(), key=lambda line: abs(lateral_m - line_lateral_at(line.lateral, forward_m)))
      ref = next((k for k in HEADING_REF_LINES if k in shown), min(shown))
      return ref, lateral_m - line_lateral_at(shown[ref].lateral, forward_m), line_slope_at(near.lateral, forward_m)
    path = self.lines.get("P")
    if path is not None and path.present:
      return "", None, line_slope_at(path.lateral, forward_m)
    return "", None, 0.0

  def _update_headings(self, dt: float, snap: bool) -> None:
    for car in self.cars.values():
      if car.zone and not car.present:
        continue
      key, rel, slope = self._road_at(car.forward, car.lateral)
      if car.present and rel is not None and key == car.lane_key and car.lane_rel is not None and dt > 0.0:
        step = rel - car.lane_rel
        raw = 0.0 if abs(step) > HEADING_LANE_JUMP_M else step / dt
        car.lane_rate += (raw - car.lane_rate) * ease(dt, HEADING_LANE_TAU_S)
      elif rel is None or key != car.lane_key:
        car.lane_rate = 0.0
      car.lane_key, car.lane_rel = key, rel
      target = road_heading_deg(slope, car.lane_rate, car.speed, car.oncoming)
      car.heading = target if snap else car.heading + (target - car.heading) * ease(dt, HEADING_TAU_S)

  def _update_alert(self, alert, dt: float, snap: bool) -> None:
    showing = alert is not None and getattr(alert, "size", 0) > 0 and bool(alert.text1 or alert.text2)
    if showing:
      if self.alert is None:
        self.alert = SmoothAlert(alert, 1.0 if snap else 0.0)
      self.alert.alert, self.alert.present = alert, True
    elif self.alert is not None:
      self.alert.present = False
    if self.alert is not None:
      target = 1.0 if self.alert.present else 0.0
      self.alert.opacity = approach(self.alert.opacity, target, dt, ALERT_FADE_IN_S if self.alert.present else ALERT_FADE_OUT_S)
      if not self.alert.present and self.alert.opacity <= 0.0:
        self.alert = None

  def _view(self) -> Layout2View:
    lanes = tuple((grid_points(line.lateral), line.style, line.opacity)
                  for key, line in self.lines.items() if key[0] in "LR" and line.opacity > 0.0)
    edges = tuple((grid_points(self.lines[key].lateral), self.lines[key].opacity)
                  for key in ("EL", "ER") if key in self.lines and self.lines[key].opacity > 0.0)
    left = grid_points(self.lines["EL"].lateral) if "EL" in self.lines else ()
    right = grid_points(self.lines["ER"].lateral) if "ER" in self.lines else ()
    path_line = self.lines.get("P")
    cars, lead = [], None
    for key, car in self.cars.items():
      if car.opacity <= 0.0:
        continue
      cars.append(SceneCar(car.lateral, car.forward, car_depth(car.forward, car.lateral), lead=car.lead, oncoming=car.oncoming,
                           blindspot=car.glow > 0.5, opacity=car.opacity, glow=car.glow, key=key, kind=car.kind,
                           heading_deg=car.heading))
      if car.lead:
        lead = LeadView(car.forward, car.lateral, car.speed * 3.6, self.lead_radar, car.opacity)
    cars.sort(key=lambda car: car.depth, reverse=True)
    return Layout2View(
      lanes=lanes, edges=edges, left_edge=left, right_edge=right,
      path=grid_points(path_line.lateral) if path_line is not None else (),
      path_opacity=path_line.opacity if path_line is not None else 0.0,
      cars=tuple(cars), lead=lead, accel_mps2=self.accel,
      alert=self.alert.alert if self.alert is not None else None,
      alert_opacity=self.alert.opacity if self.alert is not None else 0.0,
      travel_m=self.travel_m,
      turn_progress=self.turn_progress if self.turn_key is not None else None,
      ego_lamps=(self.ego_lamps[0], self.ego_lamps[1], self.ego_lamps[2]), ego_turns=(self.ego_turns[0], self.ego_turns[1]),
    )


# --- vehicle sprites -----------------------------------------------------------------------------------------------
# A car, truck, motorcycle and pedestrian built from generated three-view sheets (tools/vehicle_sheet_model.py,
# 2026-12-12; the Navdy HUD's simple shapes before) and rendered for this scene: 4 elevations x 17 yaws in
# assets/layout2_vehicles (tools/gen_layout2_vehicle_sprites.py; meta.txt for the car, meta_<kind>.txt and
# <kind>_e*_y*.png for the others), seen from the side as a forward camera sees a car off to one side (its rear level)
# and lit from above like the ego picture. Grey, painted by the draw tint; the lamp masks are tinted separately. Each
# frame is placed by the ground point under the rear centre (a person: under its middle; it has no lamps). What the GM
# camera classifies picks the kind (2026-12-01).
SPRITE_KINDS = ("car", "truck", "moto", "ped", "car_front", "truck_front")
FRONT_SUFFIX = "_front"  # the same road user coming at us (oncoming), its front showing
SPRITE_DIR = Path(__file__).resolve().parent / "assets" / "layout2_vehicles"
SPRITE_EYE_DROP_M = 3.2   # the camera height above a car's mid-height, for the viewing elevation
BODY_TONES = {  # neutral paints only, so the blue lead stays the one colour on the road
  True: ((214, 219, 225, 255), (168, 174, 182, 255), (128, 134, 142, 255)),
  False: ((150, 157, 166, 255), (118, 125, 134, 255), (92, 98, 107, 255)),
}


@dataclass(frozen=True, slots=True)
class SpriteFrame:
  name: str
  elev_deg: float
  yaw_deg: float
  width: int
  height: int
  anchor_x: float
  anchor_y: float
  px_per_m: float


# The ego pictures (Traverse and Bolt) are drawn untinted and anchored under the rear centre.
# Unknown vehicles and missing artwork use the standard car.
EGO_SPRITE_NAME = "ego_traverse"
BOLT_SPRITE_NAME = "ego_bolt"
EGO_SPRITE_KIND = "ego"
# The Traverse at its true width (2.2 m with mirrors) fills the lane by us and reads as nearer than the road under it;
# drawn a little smaller it sits in its lane like the cars ahead.
EGO_SPRITE_SCALE = VEHICLE_SCALE


def load_ego_meta(directory: Path = SPRITE_DIR, model: str = "traverse") -> dict[tuple[int, int], SpriteFrame]:
  """The ego picture's frame, drawn at EGO_SPRITE_SCALE of its true size (its px per metre divided by it)."""
  if model not in ("traverse", "bolt"):
    return {}
  name, meta = (BOLT_SPRITE_NAME, "meta_ego_bolt.txt") if model == "bolt" else (EGO_SPRITE_NAME, "meta_ego.txt")
  with open(directory / meta, encoding="utf-8") as f:
    for line in f:
      if not line.strip() or line.startswith("#"):
        continue
      w, h, ax, ay, ppm = line.split()
      elev, _ = sprite_angles(0.0, EGO_DEPTH)
      return {(0, 0): SpriteFrame(name, elev, 0.0, int(w), int(h), float(ax), float(ay),
                                  float(ppm) / EGO_SPRITE_SCALE)}
  raise ValueError(f"{meta} has no frame")


def load_sprite_meta(directory: Path = SPRITE_DIR, kind: str = "car") -> dict[tuple[int, int], SpriteFrame]:
  frames = {}
  with open(directory / ("meta.txt" if kind == "car" else f"meta_{kind}.txt"), encoding="utf-8") as f:
    for line in f:
      if not line.strip() or line.startswith("#"):
        continue
      ei, elev, yi, yaw, w, h, ax, ay, ppm = line.split()
      key = (int(ei), int(yi))
      frames[key] = SpriteFrame(f"{kind}_e{ei}_y{int(yi):02d}", float(elev), float(yaw), int(w), int(h), float(ax),
                                float(ay), float(ppm) / VEHICLE_SCALE)
  return frames


def sprite_angles(lateral_m: float, depth: float) -> tuple[float, float]:
  """(elevation, yaw) in degrees at which the scene camera sees a car: from above, and from its side when it is
  off to one side (negative yaw = the car is on our left, as in the Navdy payload)."""
  return math.degrees(math.atan2(SPRITE_EYE_DROP_M, depth)), math.degrees(math.atan2(lateral_m, depth))


def nearest_frame(frames: dict[tuple[int, int], SpriteFrame], lateral_m: float, depth: float) -> SpriteFrame:
  elev, yaw = sprite_angles(lateral_m, depth)
  return min(frames.values(), key=lambda fr: (abs(fr.elev_deg - elev) / 7.0) ** 2 + (abs(fr.yaw_deg - yaw) / 4.0) ** 2)


def _bracket(values: list[float], v: float) -> tuple[int, int, float]:
  """Indices of the two values around v and how far v is from the first (0..1), clamped at the ends."""
  if v <= values[0]:
    return 0, 0, 0.0
  for i in range(len(values) - 1):
    if v <= values[i + 1]:
      return i, i + 1, (v - values[i]) / (values[i + 1] - values[i])
  return len(values) - 1, len(values) - 1, 0.0


def sprite_blend(frames: dict[tuple[int, int], SpriteFrame], lateral_m: float,
                 depth: float, heading_deg: float = 0.0) -> list[tuple[SpriteFrame, float]]:
  """The up to four frames around the car's viewing angles with bilinear weights, heaviest first: cross-fading them
  turns a car smoothly instead of snapping from one 4-degree frame to the next. A car turned heading_deg (nose left
  positive) is seen from heading_deg further round its body (sprite_quad then lays the frame onto the screen)."""
  elevs = sorted({f.elev_deg for f in frames.values()})
  yaws = sorted({f.yaw_deg for f in frames.values()})
  by_angle = {(f.elev_deg, f.yaw_deg): f for f in frames.values()}
  elev, yaw = sprite_angles(lateral_m, depth)
  yaw += heading_deg
  e0, e1, fe = _bracket(elevs, elev)
  y0, y1, fy = _bracket(yaws, yaw)
  weights: dict[str, list] = {}
  for ei, we in ((e0, 1.0 - fe), (e1, fe)):
    for yi, wy in ((y0, 1.0 - fy), (y1, fy)):
      w = we * wy
      if w <= 1e-3:
        continue
      frame = by_angle[(elevs[ei], yaws[yi])]
      weights.setdefault(frame.name, [frame, 0.0])[1] += w
  out = sorted(((f, w) for f, w in weights.values()), key=lambda fw: -fw[1])
  total = sum(w for _, w in out)
  return [(f, w / total) for f, w in out]


def sprite_rect(frame: SpriteFrame, lateral_m: float, depth: float) -> tuple[float, float, float, float]:
  """(x, y, width, height) in design pixels: the frame's rear ground point on the car's ground point, at the scene's
  scale for that depth."""
  scale = FOCAL / depth / frame.px_per_m
  gx, gy = project_depth(lateral_m, depth)
  return gx - frame.anchor_x * scale, gy - frame.anchor_y * scale, frame.width * scale, frame.height * scale


def sprite_quad(frame: SpriteFrame, lateral_m: float, depth: float, heading_deg: float = 0.0,
                box: tuple[float, float, float, float] | None = None) -> tuple[tuple[float, float], ...]:
  """Screen corners (top-left, bottom-left, bottom-right, top-right) of a frame, or of box (x, y, width, height in its
  pixels), for a road user turned heading_deg (nose left positive) from parallel to us. The frame is drawn on the
  body's own upright plane (picked by sprite_blend for the way we see the body); the ray carries it onto the screen's
  plane: across, narrowed by cos(h) - sin(h) tan(yaw), and up by sin(h) tan(elev) per metre across, about the ground
  point under its rear (front). For a parallel projection that map is exact. heading 0 gives sprite_rect's box."""
  scale = FOCAL / depth / frame.px_per_m
  gx, gy = project_depth(lateral_m, depth)
  h = math.radians(heading_deg)
  across = math.cos(h) - math.sin(h) * (lateral_m / depth)
  shear = math.sin(h) * (SPRITE_EYE_DROP_M / depth)
  x, y, w, hh = box if box is not None else (0.0, 0.0, float(frame.width), float(frame.height))

  def at(px: float, py: float) -> tuple[float, float]:
    du, dv = px - frame.anchor_x, py - frame.anchor_y
    return gx + du * across * scale, gy + (dv - du * shear) * scale

  return at(x, y), at(x, y + hh), at(x + w, y + hh), at(x + w, y)


def body_tone(key: str, is_dark: bool) -> Color:
  tones = BODY_TONES[bool(is_dark)]
  return tones[(zlib.crc32(key.encode()) >> 4) % len(tones)]


# --- text ----------------------------------------------------------------------------------------------------------
TURN_LEFT = (1, 3)
TURN_RIGHT = (2, 4)
TURN_UTURN = 7
TURN_LABELS = {1: "좌회전", 2: "우회전", 3: "왼쪽 방향", 4: "오른쪽 방향", 5: "회전교차로", 7: "유턴", 8: "도착"}
SOURCE_LABELS = {"navdy": "나브디 경유 안내"}

# Turn icons: TMAP's own (the set the Navdy HUD drew), recoloured for the tile by tools/tbt_icons_from_tmap.py, one
# image per theme as assets/tbt/<theme>/<code>.png. carrotMan nTBTTurnType carries the code (TMAP / Naver through the
# Navdy, the phone direct link or Carrot Navi).
TBT_DIR = Path(__file__).resolve().parent / "assets" / "tbt"
TBT_NEXT_DIR = TBT_DIR.parent / "tbt_next"   # the turn after it: TMAP's second-turn icons, smaller
TBT_CODES = frozenset((6, 7, 11, 12, 13, 14, 15, 16, 17, 18, 19, 43, 44, 51, 52, 53, 54, 55, 73, 74, 75, 76,
                       101, 102, 103, 104, 105, 106, 111, 112, 113, 114, 115, 116, 117, 118, 119, 120, 121, 123, 124,
                       *range(131, 143), 151, 152, 153, 154, 175, *range(185, 190), 200, 201, 248, 249))
# carrot_serv's coarse xTurnInfo for each code (its turn_type_mapping; a code it does not map gives -1). carrotMan sends
# both from the same guidance; a code whose coarse turn differs from xTurnInfo came from elsewhere and is not used.
TBT_COARSE = {
  12: 1, 16: 1, 13: 2, 19: 2,
  102: 3, 105: 3, 112: 3, 115: 3, 7: 3, 44: 3, 17: 3, 75: 3, 76: 3, 118: 3,
  101: 4, 104: 4, 111: 4, 114: 4, 6: 4, 43: 4, 73: 4, 74: 4, 123: 4, 124: 4, 117: 4,
  **dict.fromkeys(range(131, 143), 5), 153: 6, 154: 6, 249: 6, 14: 7, 201: 8,
  51: 0, 52: 0, 53: 0, 54: 0, 55: 0,
}
# the icon for a coarse turn sent without a code it agrees with (0 straight, 1 left, 2 right, 3/4 slight left/right,
# 5 rotary, 6 tollgate, 7 U-turn, 8 arrival)
COARSE_ICONS = {0: 51, 1: 12, 2: 13, 3: 17, 4: 18, 5: 142, 6: 153, 7: 14, 8: 201}
TBT_LABELS = {
  11: "직진", 12: "좌회전", 13: "우회전", 14: "유턴", 15: "P턴",
  16: "8시 방향 좌회전", 17: "10시 방향 좌회전", 18: "2시 방향 우회전", 19: "4시 방향 우회전",
  **dict.fromkeys((6, 43, 73, 74, 117), "오른쪽 방향"), **dict.fromkeys((7, 44, 75, 76, 118), "왼쪽 방향"),
  101: "오른쪽 고속도로 입구", 102: "왼쪽 고속도로 입구", 103: "고속도로 입구",
  104: "오른쪽 고속도로 출구", 105: "왼쪽 고속도로 출구", 106: "고속도로 출구",
  111: "오른쪽 도시고속도로 입구", 112: "왼쪽 도시고속도로 입구", 113: "도시고속도로 입구",
  114: "오른쪽 도시고속도로 출구", 115: "왼쪽 도시고속도로 출구", 116: "도시고속도로 출구",
  119: "지하차도", 120: "고가도로", 121: "터널", 123: "지하차도 옆길", 124: "고가도로 옆길",
  **{130 + k: f"회전교차로 {k}시 방향" for k in range(1, 13)},
  151: "휴게소", 152: "휴게소", 153: "요금소", 154: "요금소", 249: "요금소", 175: "갈림길",
  **{184 + n: f"경유지 {n}" for n in range(1, 6)}, 200: "출발", 201: "도착",
}


FIXED_TEXT = (
  "자동 조향 · 차간 유지 수동 운전 차간 단계 앞차 없음 레이더 카메라 방면 남은 시간 분 도착 현재 제한속도 차량 상태 목적지",
  "CAN 실측 값 냉각수 배터리 오일 수명 엔진 회전 연료 주행 거리 평균 속도 직진 °C 이번 주행 자동 차량 최고 급가속 급제동 회",
  "도착 남은 거리 안내 다음",
  *TURN_LABELS.values(), *TBT_LABELS.values(), *SOURCE_LABELS.values(),
)


def fixed_codepoints() -> frozenset[int]:
  return frozenset(ord(ch) for text in FIXED_TEXT for ch in text if ord(ch) >= 0x80)


def turn_icon(turn_info: int) -> str:
  if turn_info in TURN_LEFT:
    return "left"
  if turn_info in TURN_RIGHT:
    return "right"
  if turn_info == TURN_UTURN:
    return "uturn"
  return "straight"


def tbt_code(turn_type: int, turn_info: int) -> int:
  """The TMAP code when it agrees with the coarse turn sent with it, else -1."""
  if turn_type is None or turn_type < 0 or TBT_COARSE.get(turn_type, -1) != turn_info:
    return -1
  return turn_type


def tbt_icon(turn_type: int, turn_info: int) -> int:
  """The TMAP code whose icon to draw (assets/tbt/<theme>/<code>.png): the code sent, else one for the coarse turn."""
  code = tbt_code(turn_type, turn_info)
  return code if code in TBT_CODES else COARSE_ICONS.get(turn_info, 51)


TBT_STRAIGHT = frozenset((11, 51, 52, 53, 54, 55, 248))


def next_turn(guidance) -> tuple[int, int] | None:
  """(TMAP code, metres after the coming maneuver) of the one after it, as the Navdy HUD showed it; None when there is
  none, it has no icon or it only says to keep straight on."""
  if guidance is None or guidance.next_turn_type not in TBT_CODES or guidance.next_turn_type in TBT_STRAIGHT \
     or guidance.next_gap_m <= 0:
    return None
  return guidance.next_turn_type, guidance.next_gap_m


def turn_label(turn_info: int, turn_type: int = -1) -> str:
  code = tbt_code(turn_type, turn_info)
  return TBT_LABELS[code] if code in TBT_LABELS else TURN_LABELS.get(turn_info, "직진")


def _no_spaces(text: str) -> str:
  return "".join(text.split())


MANEUVER_TEXTS = frozenset(_no_spaces(label) for label in (*TURN_LABELS.values(), *TBT_LABELS.values())
                           if "{" not in label)


def turn_road_and_label(guidance) -> tuple[str, str]:
  """The road name and the maneuver for a turn card. TMAP sends a turn with no road name as the maneuver alone
  ("우회전"), which showed it twice ("우회전 / 우회전", user 2026-12-12): such a main text is no road and is dropped."""
  road = " ".join(str(guidance.main_text or "").split())
  label = turn_label(guidance.turn_info, guidance.turn_type)
  if road and (_no_spaces(road) == _no_spaces(label) or _no_spaces(road) in MANEUVER_TEXTS):
    road = ""
  return road, label


def format_turn_distance(distance_m: int, is_metric: bool = True) -> tuple[str, str]:
  """1013 m -> ("1.0", "km"); 350 m -> ("350", "m"); imperial: miles from 0.1 mi up, feet below."""
  distance_m = max(0, int(distance_m))
  if not is_metric:
    miles = distance_m / 1609.344
    if miles >= 0.1:
      return f"{miles:.1f}", "mi"
    return f"{round_half_up(distance_m * 3.28084 / 10.0) * 10}", "ft"
  meters = round_half_up(distance_m / 10.0) * 10
  if meters >= 1000:
    return f"{distance_m / 1000.0:.1f}", "km"
  return f"{meters}", "m"


def format_goal_distance(distance_m: int, is_metric: bool = True) -> str:
  if is_metric:
    return f"{max(0, distance_m) / 1000.0:.1f} km"
  return f"{max(0, distance_m) / 1609.344:.1f} mi"


def kst_clock_12h(epoch_s: float) -> str:
  """Same 12-hour, no AM/PM form as the cluster clock (kst_clock_text_12h)."""
  t = time.gmtime(epoch_s + 9 * 3600)
  return f"{t.tm_hour % 12 or 12}:{t.tm_min:02d}"


def arrival_text(goal_time_s: int, now_epoch_s: float | None = None) -> str:
  now = time.time() if now_epoch_s is None else now_epoch_s  # noqa: TID251 -- an arrival time needs the wall clock
  return kst_clock_12h(now + max(0, goal_time_s))


def remaining_minutes_text(goal_time_s: int) -> str:
  minutes = round_half_up(max(0, goal_time_s) / 60.0)
  if minutes >= 60:
    return f"{minutes // 60}시간 {minutes % 60}분"
  return f"{minutes}분"


def route_strip_parts(guidance: HudRouteGuidance, is_metric: bool = True,
                      now_epoch_s: float | None = None) -> list[list[tuple[str, str]]]:
  """The small arrival row at the bottom while navigating: "도착 5:47 (30분)" and the remaining distance, each a run of
  (text, kind) with kind "label", "value" or "unit" ("--" when unknown)."""
  if guidance.goal_time_s > 0:
    arrival = [("도착", "label"), (arrival_text(guidance.goal_time_s, now_epoch_s), "value"),
               (f"({remaining_minutes_text(guidance.goal_time_s)})", "unit")]
  else:
    arrival = [("도착", "label"), ("--", "value")]
  if guidance.goal_distance_m > 0:
    value, unit = format_goal_distance(guidance.goal_distance_m, is_metric).split(" ")
    distance = [(value, "value"), (unit, "unit")]
  else:
    distance = [("--", "value")]
  return [arrival, distance]


TRAFFIC_STATUSES = ("G", "O", "R", "U")   # free, slow, jammed, not known (what the navigation bridge sends)


def traffic_bar(guidance: HudRouteGuidance) -> tuple[float, list[tuple[float, float, str]]] | None:
  """The route's traffic bar: where the car is along it (0..1) and its sections as (start, end, status) fractions;
  None without one, or when nothing on it is known. The car has covered what the bar's length has over the remaining
  distance, so this holds whether the bar covers the whole route or the rest of it from when it came."""
  total = guidance.traffic_total_m
  if total <= 0 or all(status == "U" for _end, status in guidance.traffic):
    return None
  passed = min(total, max(0, total - guidance.goal_distance_m)) if guidance.goal_distance_m > 0 else 0
  sections, start = [], 0
  for end, status in guidance.traffic:
    sections.append((start / total, end / total, status))
    start = end
  return passed / total, sections


def guidance_visible(guidance: HudRouteGuidance | None) -> bool:
  return guidance is not None and guidance.turn_distance_m > 0


def status_chip(state: ClusterUiState) -> tuple[str, bool]:
  """The top-centre chip: what openpilot is doing right now, and whether it is engaged."""
  longitudinal = state.cruise_display_state == "engaged"
  lateral = bool(state.lfa_active)
  if longitudinal and lateral:
    return "자동 조향 · 차간 유지", True
  if lateral:
    return "자동 조향", True
  if longitudinal:
    return "차간 유지", True
  return "수동 운전", False


def speed_unit(is_metric: bool) -> str:
  return "km/h" if is_metric else "mph"


def round_half_up(value: float) -> int:
  """60.5 -> 61 like the car's own cluster (Python's round() would give 60)."""
  return int(math.floor(value + 0.5))


def display_speed(value_kph: float | None, is_metric: bool) -> int:
  value = max(0.0, float(value_kph or 0.0))
  return round_half_up(value if is_metric else value / 1.609344)


def lead_speed_kph(vehicle: DetectedVehicle, ego_kph: float) -> float | None:
  if vehicle.absolute_speed_kph is not None:
    return vehicle.absolute_speed_kph
  if vehicle.relative_speed_mps is not None:
    return ego_kph + vehicle.relative_speed_mps * 3.6
  return None


def _duration_text(seconds: float) -> tuple[str, str]:
  minutes = int(max(0.0, seconds) // 60)
  return (f"{minutes // 60}:{minutes % 60:02d}", "") if minutes >= 60 else (f"{minutes}", "분")


def trip_headline(trip: TripReportState | None, is_metric: bool = True) -> list[tuple[str, str, str]]:
  """The trip card's three big numbers: distance, time, average speed ("--" until known)."""
  unit_d, unit_v = ("km" if is_metric else "mi"), speed_unit(is_metric)
  if trip is None:
    return [("주행 거리", "--", unit_d), ("주행 시간", "--", ""), ("평균 속도", "--", unit_v)]
  distance = "--" if trip.distance_m <= 0.0 else f"{trip.distance_m / (1000.0 if is_metric else 1609.344):.1f}"
  average = (f"{display_speed(trip.average_speed_kph, is_metric):d}"
             if trip.moving_time_s > 0.0 and trip.average_speed_kph > 0.0 else "--")
  time_value, time_unit = _duration_text(trip.duration_s)
  return [("주행 거리", distance, unit_d), ("주행 시간", time_value, time_unit), ("평균 속도", average, unit_v)]


def trip_auto_ratio(trip: TripReportState | None) -> float | None:
  """Share of this drive's moving time with openpilot driving (0..100), once the car has moved."""
  if trip is None or trip.moving_time_s <= 0.0:
    return None
  return max(0.0, min(100.0, float(trip.auto_ratio_percent)))


VEHICLE_READINGS_MAX = 4
Reading = tuple[str, str, str, float | None]  # (label, value, unit, gauge 0..1 or None)


def _clamp_gauge(gauge: float | None) -> float | None:
  return None if gauge is None else max(0.0, min(1.0, gauge))


def _car_reading(item: int, info: HudVehicleInfo | None) -> tuple[str, str | None, str, float | None]:
  """(label, value or None when the car does not report it, unit, gauge) for one ClusterHudVehicleSlot car item."""
  def pick(name: str) -> float | None:
    return None if info is None else getattr(info, name)
  if item == _cfg.VEHICLE_SLOT_FUEL:
    v = pick("fuel_percent")
    return "연료", None if v is None else f"{round_half_up(v):d}", "%", None if v is None else v / 100.0
  if item == _cfg.VEHICLE_SLOT_OIL_LIFE:
    v = pick("oil_life_percent")
    return "오일 수명", None if v is None else f"{round_half_up(v):d}", "%", None if v is None else v / 100.0
  if item == _cfg.VEHICLE_SLOT_BATTERY:
    v = pick("battery_voltage")
    return "배터리", None if v is None else f"{v:.1f}", "V", None if v is None else (v - 11.5) / (14.8 - 11.5)
  if item == _cfg.VEHICLE_SLOT_COOLANT:
    v = pick("coolant_temp_c")
    return "냉각수", None if v is None else f"{round_half_up(v):d}", "°C", None
  if item == _cfg.VEHICLE_SLOT_INTAKE:
    v = pick("intake_temp_c")
    return "흡기", None if v is None else f"{round_half_up(v):d}", "°C", None
  if item == _cfg.VEHICLE_SLOT_GENERATOR:
    v = pick("generator_load_percent")
    return "발전기", None if v is None else f"{round_half_up(v):d}", "%", None if v is None else v / 100.0
  if item == _cfg.VEHICLE_SLOT_OUTSIDE:
    v = pick("outside_temp_c")
    return "바깥", None if v is None else f"{round_half_up(v):d}", "°C", None
  if item == _cfg.VEHICLE_SLOT_RPM:
    v = pick("engine_rpm")
    return "엔진 회전", None if v is None else f"{round_half_up(v):,d}", "rpm", None
  raise ValueError(f"not a car reading: {item}")


# What an all-Auto card shows, in this order: the engine and charging readings first (the outside temperature and the
# fuel have their own place in the status line), then fuel and oil life for a car that reports fewer.
AUTO_READING_ORDER = (_cfg.VEHICLE_SLOT_BATTERY, _cfg.VEHICLE_SLOT_COOLANT, _cfg.VEHICLE_SLOT_INTAKE, _cfg.VEHICLE_SLOT_GENERATOR,
                      _cfg.VEHICLE_SLOT_FUEL, _cfg.VEHICLE_SLOT_OIL_LIFE, _cfg.VEHICLE_SLOT_RPM)
TRIP_ITEMS = (_cfg.VEHICLE_SLOT_TOP_SPEED, _cfg.VEHICLE_SLOT_HARD_ACCEL, _cfg.VEHICLE_SLOT_HARD_BRAKE)


def vehicle_readings(info: HudVehicleInfo | None) -> list[Reading]:
  """Up to four readings the car reports, battery first. The Traverse and the Malibu report battery (the Malibu's is the
  body module's voltage), coolant, intake air and generator load; the Traverse also fuel and oil life."""
  out: list[Reading] = []
  for item in AUTO_READING_ORDER:
    label, value, unit, gauge = _car_reading(item, info)
    if value is not None:
      out.append((label, value, unit, _clamp_gauge(gauge)))
  return out[:VEHICLE_READINGS_MAX]


VEHICLE_SLOTS_AUTO = _cfg.VEHICLE_SLOTS_AUTO


def normalize_vehicle_slots(slots) -> tuple[int, ...]:
  """Four slot values (missing ones Auto), each through cluster_config.normalize_vehicle_slot."""
  values = list(slots or ())[:VEHICLE_READINGS_MAX]
  values += [_cfg.VEHICLE_SLOT_AUTO] * (VEHICLE_READINGS_MAX - len(values))
  return tuple(_cfg.normalize_vehicle_slot(v) for v in values)


def vehicle_card_cells(info: HudVehicleInfo | None, trip: TripReportState | None, slots=_cfg.VEHICLE_SLOTS_AUTO,
                       is_metric: bool = True) -> tuple[str, list[Reading]]:
  """(title, cells) for the vehicle card under ClusterHudVehicleSlot1..4. All Auto: what the car reports, or this
  drive's extremes when it reports nothing. Otherwise cell by cell: a picked value (\"--\" when the car does not
  report it), Empty leaves the cell out, Auto takes the next reported value no other cell picked."""
  slots = normalize_vehicle_slots(slots)
  if all(s == _cfg.VEHICLE_SLOT_AUTO for s in slots):
    readings = vehicle_readings(info)
    return ("차량", readings) if readings else ("이번 주행 기록", trip_extras(trip, is_metric))
  trip_cells = dict(zip(TRIP_ITEMS, trip_extras(trip, is_metric) if trip is not None else
                        [("최고 속도", "--", speed_unit(is_metric), None), ("급가속", "--", "회", None), ("급제동", "--", "회", None)],
                        strict=True))
  picked = set(slots)
  auto_pool = [item for item in AUTO_READING_ORDER if item not in picked and _car_reading(item, info)[1] is not None]
  cells: list[Reading] = []
  car_cell = False
  for slot in slots:
    if slot == _cfg.VEHICLE_SLOT_EMPTY:
      continue
    if slot == _cfg.VEHICLE_SLOT_AUTO:
      if not auto_pool:
        continue
      slot = auto_pool.pop(0)
    if slot in trip_cells:
      cells.append(trip_cells[slot])
      continue
    label, value, unit, gauge = _car_reading(slot, info)
    cells.append((label, "--" if value is None else value, unit, _clamp_gauge(gauge)))
    car_cell = True
  return ("차량" if car_cell or not cells else "이번 주행 기록"), cells


def trip_extras(trip: TripReportState | None, is_metric: bool = True) -> list[tuple[str, str, str, float | None]]:
  """For a car that reports no readings: this drive's top speed and its hard accelerations and brakes."""
  if trip is None:
    return []
  top = f"{display_speed(trip.max_speed_kph, is_metric):d}" if trip.max_speed_kph > 0.0 else "--"
  return [("최고 속도", top, speed_unit(is_metric), None), ("급가속", f"{int(trip.hard_accel_count)}", "회", None),
          ("급제동", f"{int(trip.hard_brake_count)}", "회", None)]


def gear_letter(gear_text: str | None) -> str:
  """P/R/N are shown as is; anything else that moves forward (D, S, L, M, B) lights the fourth slot."""
  gear = (gear_text or "").strip().upper()
  return gear[:1] if gear else ""


def accel_bar(accel_mps2: float | None) -> tuple[float, float]:
  """(start offset, width) in px of the acceleration bar around its centre; +-2 m/s^2 fills each 196 px half."""
  try:
    value = float(accel_mps2 or 0.0)
  except (TypeError, ValueError):
    value = 0.0
  if not math.isfinite(value):
    value = 0.0
  span = max(-2.0, min(2.0, value)) / 2.0 * 196.0
  return (0.0, span) if span >= 0.0 else (span, -span)


# --- live inputs ---------------------------------------------------------------------------------------------------
def _finite(value) -> float | None:
  try:
    out = float(value)
  except (TypeError, ValueError):
    return None
  return out if math.isfinite(out) else None


def _field(obj, name: str, default=None):
  try:
    return getattr(obj, name)
  except Exception:
    return default


def vehicle_info_from_car_state(car_state) -> HudVehicleInfo | None:
  """carState display-only readings (Traverse: outsideAirTemp, vehicleCare fuel/oil/battery; Malibu: vehicleCare
  system voltage, coolant, intake air and generator load; Elantra: outsideAirTemp, vehicleCare fuel/battery/coolant/
  intake air/diesel; any car: fuelGauge, engineRpm)."""
  if car_state is None:
    return None
  outside = None
  oat = _field(car_state, "outsideAirTemp")
  if oat is not None and bool(_field(oat, "valid", False)):
    outside = _finite(_field(oat, "celsius"))
  fuel = oil = battery = coolant = intake = generator = None
  care = _field(car_state, "vehicleCare")
  if care is not None:
    if bool(_field(care, "fuelLevelValid", False)):
      level = _finite(_field(care, "fuelLevel"))
      fuel = None if level is None else max(0.0, min(100.0, level * 100.0))
    if bool(_field(care, "engineValid", False)):
      oil = _finite(_field(care, "oilLifePercent"))
    if bool(_field(care, "batteryValid", False)):
      battery = _finite(_field(care, "batteryVoltage"))
    if battery is None and bool(_field(care, "systemVoltageValid", False)):
      battery = _finite(_field(care, "systemVoltage"))  # Malibu: the body module's voltage, no battery sensor
    if bool(_field(care, "engineTempValid", False)):
      coolant = _finite(_field(care, "coolantTempC"))
      intake = _finite(_field(care, "intakeAirTempC"))
    if bool(_field(care, "generatorLoadValid", False)):
      generator = _finite(_field(care, "generatorLoadPercent"))
  if fuel is None:
    gauge = _finite(_field(car_state, "fuelGauge"))
    if gauge is not None and 0.0 < gauge <= 1.0:
      fuel = gauge * 100.0
  rpm = _finite(_field(car_state, "engineRpm"))
  if rpm is not None and rpm <= 0.0:
    rpm = None
  info = HudVehicleInfo(outside_temp_c=outside, fuel_percent=fuel, oil_life_percent=oil, battery_voltage=battery,
                        coolant_temp_c=coolant, engine_rpm=rpm, intake_temp_c=intake, generator_load_percent=generator,
                        diesel=care is not None and bool(_field(care, "dieselEngine", False)))
  return None if info == HudVehicleInfo() else info


def auto_hold_from_car_state(car_state) -> HudAutoHold | None:
  """carState.autoHoldSession (selfdrive/car/auto_hold_session.py, Traverse): the running hold's time, or the 4 s
  after the parking brake took it over; None when the car does not report it (valid false) or nothing is held."""
  session = _field(car_state, "autoHoldSession") if car_state is not None else None
  if session is None or not bool(_field(session, "valid", False)):
    return None
  elapsed = _finite(_field(session, "elapsedS"))
  if elapsed is None:
    return None
  if bool(_field(session, "active", False)):
    return HudAutoHold(max(0.0, elapsed))
  if bool(_field(session, "epbTransferred", False)):
    return HudAutoHold(max(0.0, elapsed), epb_transferred=True)
  return None


LONG_ACTUATOR_DEADBAND = 0.05   # m/s²: within it openpilot neither pushes nor brakes (Navdy's "coast")


def longitudinal_actuator(active: bool, car_control, car_output) -> tuple[str, float]:
  """What openpilot's longitudinal control does now and how hard, as the Navdy HUD's pedals show it (navdy display
  _longitudinal_actuator): from carOutput's accel (the one sent to the car, m/s²), "accelerator" above +0.05 and
  "brake" below -0.05 with strength |accel| capped at 1, "coast" between; "none" unless openpilot is active and its
  longitudinal control is on (carControl.longActive)."""
  if not active or car_control is None or not bool(_field(car_control, "longActive", False)):
    return "none", 0.0
  try:
    accel = float(_field(_field(car_output, "actuatorsOutput", None), "accel", math.nan))
  except (TypeError, ValueError):
    return "none", 0.0
  if not math.isfinite(accel):
    return "none", 0.0
  if accel > LONG_ACTUATOR_DEADBAND:
    return "accelerator", min(1.0, accel)
  if accel < -LONG_ACTUATOR_DEADBAND:
    return "brake", min(1.0, -accel)
  return "coast", 0.0


class PhoneManeuverDistance:
  """The phone's own distance to the coming maneuver, for a code carrotMan gives none for.

  carrot_serv makes xDistToTurn from the phone's distance (nTBTDist) only for the codes its turn_type_mapping maps to a
  turn (xTurnInfo > 0). For every other code the phone sends (18 "2시 방향 우회전", 11 straight, the notices 51-55, ...)
  xDistToTurn stays 0 or keeps counting down below it, and the guidance card went away: 46% of the time a route ran on
  12/14-15 (code 18 for four minutes, 19:13-19:17). navInstructionCarrot carries the phone's distance for every code
  (maneuverDistance). The phone sends a new one about once a second (12/14: median 1.0 s, up to 7 s), so in between it
  counts down by the distance driven since, as carrot_serv does with xDistToTurn."""

  MAX_STEP_S = 0.5   # a longer gap between updates (a stall) counts as this much driving, not more

  def __init__(self) -> None:
    self.raw_m = 0.0
    self.driven_m = 0.0
    self.last_s: float | None = None

  def update(self, raw_m: float | None, v_ego: float | None, now_s: float) -> int:
    """raw_m: navInstructionCarrot.maneuverDistance while it is fresh and valid, else None. Returns metres, 0 none."""
    if self.last_s is not None and v_ego is not None and math.isfinite(v_ego):
      self.driven_m += max(0.0, v_ego) * min(max(0.0, now_s - self.last_s), self.MAX_STEP_S)
    self.last_s = now_s
    if raw_m is None or not math.isfinite(raw_m) or raw_m <= 0.0:
      self.raw_m = self.driven_m = 0.0
      return 0
    if raw_m != self.raw_m:
      self.raw_m, self.driven_m = raw_m, 0.0
    return max(0, int(round(self.raw_m - self.driven_m)))


def route_guidance_from_carrot_man(carrot_man, phone_distance_m: int = 0) -> HudRouteGuidance | None:
  """The next maneuver while carrotMan has a route (navigation app or Navdy); None without one.

  phone_distance_m (PhoneManeuverDistance) stands in for xDistToTurn when carrot_serv made none for the code
  (xTurnInfo 0 or below with a code sent)."""
  if carrot_man is None:
    return None
  active = bool(_field(carrot_man, "externalNavigationActive", False)) or int(_field(carrot_man, "activeCarrot", 0) or 0) >= 2
  turn_distance = int(_field(carrot_man, "xDistToTurn", 0) or 0)
  turn_info = int(_field(carrot_man, "xTurnInfo", -1))
  turn_type = int(_field(carrot_man, "nTBTTurnType", -1))
  if turn_info <= 0 and turn_type >= 0:
    turn_distance = int(phone_distance_m)
  if not active or turn_distance <= 0:
    return None
  return HudRouteGuidance(
    turn_distance_m=turn_distance,
    turn_info=turn_info,
    main_text=str(_field(carrot_man, "szTBTMainText", "") or "").strip(),
    goal_distance_m=max(0, int(_field(carrot_man, "nGoPosDist", 0) or 0)),
    goal_time_s=max(0, int(_field(carrot_man, "nGoPosTime", 0) or 0)),
    source=str(_field(carrot_man, "externalNavigationSource", "") or "").strip().lower(),
    turn_type=turn_type,
    next_turn_type=int(_field(carrot_man, "nTBTTurnTypeNext", -1)),
    next_gap_m=int(_field(carrot_man, "nTBTDistNext", 0)),
    **dict(zip(("traffic_total_m", "traffic"), route_traffic_from_carrot_man(carrot_man), strict=True)),
  )


def route_guiding(carrot_man) -> bool:
  """Whether navigation guides along a route. Its app also counts as active when it only warns of cameras, so this goes by the
  distance to the destination."""
  return carrot_man is not None and int(_field(carrot_man, "nGoPosDist", 0) or 0) > 0


ROAD_LABEL_PERIOD_S = 5.0   # how long the road pill shows each name
ROAD_LABEL_FADE_S = 0.35    # and how long it fades between them


def road_labels_from_carrot_man(carrot_man) -> tuple[tuple[str, str], ...]:
  """The road pill's names from carrotMan: the road the car is on, then the destination (labelled), each when known."""
  if carrot_man is None:
    return ()
  road = " ".join(str(_field(carrot_man, "routeRoadName", "") or "").split())
  destination = " ".join(str(_field(carrot_man, "routeDestinationName", "") or "").split())
  labels = [("", road)] if road else []
  if destination and destination != road:
    labels.append(("목적지", destination))
  return tuple(labels)


def road_label_at(count: int, now_s: float) -> tuple[int, float]:
  """Which of count names the road pill shows at now_s and how opaque (fading out and in around each switch)."""
  if count <= 0:
    return -1, 0.0
  if count == 1:
    return 0, 1.0
  phase = now_s % (ROAD_LABEL_PERIOD_S * count)
  index, into = int(phase // ROAD_LABEL_PERIOD_S), phase % ROAD_LABEL_PERIOD_S
  edge = min(into, ROAD_LABEL_PERIOD_S - into)
  return index, min(1.0, edge / ROAD_LABEL_FADE_S)


def route_traffic_from_carrot_man(carrot_man) -> tuple[int, tuple[tuple[int, str], ...]]:
  """carrotMan routeTrafficTotalMeters / routeTrafficSegments as (length, ((end m, status), ...)); (0, ()) when there
  is none or it does not hold together (ends rising up to the length, statuses G / O / R / U)."""
  try:
    total = int(_field(carrot_man, "routeTrafficTotalMeters", 0) or 0)
    sections, previous = [], 0
    for item in _field(carrot_man, "routeTrafficSegments", None) or ():
      end, status = int(_field(item, "endM", 0) or 0), str(_field(item, "status", "") or "")
      if not previous < end <= total or status not in TRAFFIC_STATUSES:
        return 0, ()
      sections.append((end, status))
      previous = end
  except (TypeError, ValueError):
    return 0, ()
  return (total, tuple(sections)) if total > 0 and sections else (0, ())
