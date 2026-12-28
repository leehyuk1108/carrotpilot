"""Draws the custom cluster's road (cluster_road.py) with what is painted on it and its traffic light (cluster_roadmarks.py),
mixed into ClusterUiRenderer. Only ClusterHudDisplayMode 3 and 5 come here: layout 2, and mode 4 while it has no picture, keep
cluster_layout2_draw._l2_scene.

All flat things go to the GPU in a few calls (cluster_ar_draw.Canvas). The road users are clay models: their corners stay on
the GPU and the projection does the rest. Mode 3's render target has no depth buffer, so a model's faces are put in order,
the far ones first, once for each direction that it is seen from. Mode 5's camera moves and its target has one
(cluster_ffsd_draw.py, where our car is a model too).
"""
from __future__ import annotations

import math
import traceback
from pathlib import Path

import numpy as np
import pyray as rl

try:
  import cluster_layout2 as L2
  import cluster_layout2_draw as L2D
  import cluster_layout3 as L3
  import cluster_road as R
  from cluster_ar_draw import Canvas
  from cluster_roadmarks import FAINT, STRANDS, RoadMarksView, SignalRule, SignalView, courses, joined, with_corners, without
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_layout2_draw as L2D
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_road as R
  from openpilot.selfdrive.carrot.cluster.cluster_ar_draw import Canvas
  from openpilot.selfdrive.carrot.cluster.cluster_roadmarks import (FAINT, STRANDS, RoadMarksView, SignalRule, SignalView, courses, joined, with_corners,
                                                                    without)

CLAY = Path(__file__).resolve().parent / "assets" / "clay_vehicles.npz"
CLAY_LENGTH_M = {"car": 4.12, "truck": 5.01, "moto": 2.0, "ped": 0.3}
TURN_STEP_DEG = 12           # one order of faces for this much of turning
COVER_CELL_M = 0.11
MARKS_FAR_FADE = (30.0, 74.0)
OWN_LINE_M = 10.0            # how far ahead the model's line is looked for beside our lane
OWN_LINE_OFF_M = 1.0
SOFT_PX = 0.75
RETRY_S = 10.0


def uncovered(places: np.ndarray, look: np.ndarray, right: np.ndarray) -> np.ndarray:
  """Which of a model's faces nothing covers from there, on a coarse grid and in doubt kept: a half transparent car, coming or
  going, must not show what is inside it."""
  up = np.cross(look, right)
  across, high, deep = places @ right, places @ up, places @ look
  col = ((across - across.min()) / COVER_CELL_M).astype(int) + 1
  row = ((high - high.min()) / COVER_CELL_M).astype(int) + 1
  first = np.full((row.max() + 2, col.max() + 2), np.inf)
  np.minimum.at(first, (row, col), deep)
  around = np.full_like(first, -np.inf)
  for i in (-1, 0, 1):
    for j in (-1, 0, 1):
      around[1:-1, 1:-1] = np.maximum(around[1:-1, 1:-1], first[1 + i:first.shape[0] - 1 + i, 1 + j:first.shape[1] - 1 + j])
  return deep <= around[row, col] + 0.10


def upload(points: np.ndarray, colors: np.ndarray, faces: np.ndarray, changes: bool = False, normals: np.ndarray | None = None,
           places: np.ndarray | None = None):
  """A mesh on the GPU: n x 3 float32, n x 4 uint8, 3 m uint16, and n x 3 and n x 2 float32 (in a picture). changes: its colours will."""
  ffi, mesh = rl.ffi, rl.Mesh()
  mesh.vertexCount, mesh.triangleCount = len(points), len(faces) // 3
  for field, kind_of, values in (("vertices", "float *", points), ("colors", "unsigned char *", colors), ("indices", "unsigned short *", faces),
                                 ("normals", "float *", normals), ("texcoords", "float *", places)):
    if values is None:
      continue
    values = np.ascontiguousarray(values)
    memory = rl.mem_alloc(values.nbytes)
    ffi.memmove(memory, ffi.from_buffer(values), values.nbytes)
    setattr(mesh, field, ffi.cast(kind_of, memory))
  held = ffi.new("Mesh *", mesh)
  rl.upload_mesh(held, changes)
  return held


def draw_deep(meshes: list, matrix, sheer: bool) -> None:
  """With the depth buffer. sheer: it is half transparent, and must not show what is inside it."""
  rl.rl_enable_depth_test()
  rl.rl_enable_depth_mask()
  rl.rl_disable_backface_culling()
  try:
    if sheer:
      rl.rl_color_mask(False, False, False, False)
      try:
        for mesh, material in meshes:
          rl.draw_mesh(mesh, material, matrix)
      finally:
        rl.rl_color_mask(True, True, True, True)
    for mesh, material in meshes:
      rl.draw_mesh(mesh, material, matrix)
  finally:
    rl.rl_enable_backface_culling()
    rl.rl_disable_depth_test()


class ClayModels:
  """The road users' models; one is made ready when it is first seen from a direction."""

  def __init__(self) -> None:
    with np.load(CLAY) as f:
      self.data = {name: f[name] for name in f.files}
    self.kinds = {name.split("_")[0] for name in self.data}
    self.meshes: dict[tuple[str, int | None], object] = {}
    self.material = None

  def _mesh(self, kind: str, turn: int | None):
    """turn None: all of its faces, for a target with a depth buffer."""
    held = self.meshes.get((kind, turn))
    if held is None:
      held = self.meshes[(kind, turn)] = self._make(kind, None if turn is None else math.radians(turn * TURN_STEP_DEG))
    return held

  def _faces(self, kind: str, points: np.ndarray, turn: float) -> np.ndarray:
    """The triangles that can be seen from there, the furthest first."""
    quads = self.data[f"{kind}_quads"].astype(int)
    a, b, c, d = (points[quads[:, i]] for i in range(4))
    normal = np.cross(c - a, d - b)
    middle = points[quads].mean(axis=1)
    half = math.radians(TURN_STEP_DEG * 0.5 + 3.0)
    seen = np.zeros(len(quads), bool)
    for around in (-half, 0.0, half):
      for down in (0.05, 0.28, 0.55):
        s, c = math.sin(turn + around), math.cos(turn + around)
        look = np.array([s * math.cos(down), -math.sin(down), c * math.cos(down)])
        seen |= (normal @ look < 0.0) & uncovered(middle, look, np.array([c, 0.0, -s]))
    quads = quads[seen]
    look = np.array([math.sin(turn), -0.36, math.cos(turn)])
    order = np.argsort(-(points[quads].mean(axis=1) @ look), kind="stable")
    return quads[order][:, [0, 1, 2, 0, 2, 3]].reshape(-1).astype(np.uint16)

  def _make(self, kind: str, turn: float | None):
    points = (self.data[f"{kind}_points"].astype(np.float32) * (float(self.data[f"{kind}_scale"]) / 32767.0)).astype(np.float32)
    faces = self._faces(kind, points, turn) if turn is not None else self.data[f"{kind}_quads"][:, [0, 1, 2, 0, 2, 3]].reshape(-1).astype(np.uint16)
    color = np.full((len(points), 4), 255, np.uint8)
    color[:, :3] = self.data[f"{kind}_light"][:, None]
    return upload(points, color, faces)

  def draw(self, eye: R.Eye, kind: str, x: float, y: float, right: float, ahead: float, color, alpha: float, by_front: bool,
           scale: float = R.CAR_SCALE) -> None:
    if kind not in self.kinds:
      kind = "car"
    if self.material is None:
      self.material = rl.load_material_default()
    turn = None
    if not eye.moves:
      # where we look at it from, as the model sees it
      seen = math.atan2(y, x - R.EYE_X) - math.atan2(right, ahead)
      turn = round(math.degrees((seen + math.pi) % (2.0 * math.pi) - math.pi) / TURN_STEP_DEG)
    held = self._mesh(kind, turn)
    self.material.maps[0].color = rl.Color(*(int(v) for v in color), int(round(255 * alpha)))
    matrix = rl.Matrix(*eye.matrix(x, y, right, ahead, scale, CLAY_LENGTH_M[kind] if by_front else 0.0))
    if turn is None:
      draw_deep([(held[0], self.material)], matrix, alpha < 1.0)
      return
    rl.rl_disable_backface_culling()
    try:
      rl.draw_mesh(held[0], self.material, matrix)
    finally:
      rl.rl_enable_backface_culling()

  def close(self) -> None:
    for held in self.meshes.values():
      rl.unload_mesh(held[0])
    self.meshes.clear()
    if self.material is not None:
      rl.unload_material(self.material)
      self.material = None


class RoadDrawMixin:
  def _road_scene_safe(self, state, view) -> bool:
    """False: it could not be drawn, and layout 2's road is to be drawn for a while instead."""
    now = self._l2_now()
    if now < self.__dict__.get("_road_off_until", -math.inf):
      return False
    self.__dict__["_road_l3_view"] = view
    try:
      if self.ffsd_mode:
        self._ffsd_scene(state, view)
      else:
        self._road_scene(state, R.PANEL)
    except Exception:
      print(f"Custom cluster road failed, drawing the old one for {RETRY_S:.0f} s:\n{traceback.format_exc()}", flush=True)
      self._close_road()
      self.__dict__["_road_off_until"] = now + RETRY_S
      return False
    return True

  def _road_canvas_held(self) -> Canvas:
    """What the road is drawn with, in this mode and in the FFSD cluster."""
    canvas = self.__dict__.get("_road_canvas")
    if canvas is None:
      canvas = self.__dict__["_road_canvas"] = Canvas()
    return canvas

  def _road_way_paint(self, state):
    """The color of our way, in this mode and in the FFSD cluster."""
    held = self.__dict__.get("_road_way_held")
    if held is None:
      held = self.__dict__["_road_way_held"] = R.WayPaint()
    return held.update(L3.way_kind(state), self._l2_now())

  def _road_signal_rule(self) -> SignalRule:
    """Who told of the light last: the same for this road and the FFSD cluster's, so that a red one stays red from one to the other."""
    rule = self.__dict__.get("_road_signal_held")
    if rule is None:
      rule = self.__dict__["_road_signal_held"] = SignalRule()
    return rule

  def _road_scene(self, state, eye: R.Eye) -> None:
    """The whole drawn road, in panel coordinates."""
    view, now = self._l2_view, self._l2_now()
    canvas, marks = self._road_canvas_held(), self.__dict__.get("_road_marks")
    if marks is None:
      marks = self.__dict__["_road_marks"] = RoadMarksView(self._road_signal_rule())
    before = self.__dict__.get("_road_last")
    self.__dict__["_road_last"] = now
    dt = 0.0 if before is None or not 0.0 <= now - before <= 1.0 else now - before
    painted = marks.update(state, now)
    light = marks.light(state, view.path or state.model_path, now, dt)

    lamps = self._l2_exterior_lamps(state)
    told = marks.road if painted else 0.0
    middle = R.Middle(marks.middle()) if told > 0.0 else None
    gaps = marks.open_now() if painted else []
    solid, dashed = (R.cut_up(eye, without(runs, gaps)) for runs in ([(eye.near, R.FAR_M, 1.0)], R.dash_runs(view.travel_m)))
    # as one ground where roads meet: what lies over other ground must not be darker there
    united = painted and bool(marks.roads or marks.ends)
    if united:
      self._road_union(canvas, eye, lambda: self._road_all_ground(canvas, eye, view, state, middle, marks, told))
    if told < 1.0:
      self._road_ground(canvas, eye, view, state, 1.0 - told, not united)
    if middle is not None:
      if not united:
        self._road_told_ground(canvas, eye, middle, marks, told)
      self._road_told_ends(canvas, eye, middle, marks, told)
      self._road_lane_light(canvas, eye, middle, marks, told, now)
    if painted and marks.roads:
      self._road_sides(canvas, eye, marks)
    if lamps >= 2:
      canvas.grid(*R.beams(eye, lamps))
    if told < 1.0:
      self._road_lines(canvas, eye, view.lanes, solid, dashed, 1.0 - told)
    if middle is not None:
      self._road_told_lines(canvas, eye, middle, marks, solid, dashed, told)
      self._road_lines(canvas, eye, unseen_lines(view.lanes, middle, marks), solid, dashed, told)
    way = R.steady_way(view.path) if view.path_opacity > 0.0 and len(view.path) > 1 else None
    under = self._road_shapes(canvas, eye, marks, marks.paint, way) if painted else None
    self._road_path(canvas, eye, view, way, dt, state, marks.end_now() if painted else None)
    if under is not None:
      canvas.add(under)
    self._road_things(canvas, eye, state, view, light, marks if painted else None)

  def _road_lane_light(self, canvas, eye, middle, marks, told: float, now: float) -> None:
    """The light on the lanes that the navigation wants us in."""
    end = marks.end_now()
    for lane, alpha in marks.lit.now():
      off = (lane + R.LIGHT_ACROSS) * marks.width
      s = np.repeat(eye.grid[:, None], len(off), axis=1)
      x, y, seen = middle.beside(s, np.broadcast_to(off, s.shape))
      points = R.on_ground(eye, np.stack([x, y], axis=-1))
      light = R.light_along(eye.grid, now) * alpha * told
      if end is not None:
        light = light * (1.0 - end[1] * R.smooth(eye.grid, end[0] - 4.0, end[0]))
      canvas.grid(points, R.rgba(marks.lit.color, light[:, None] * seen * R.LIGHT_SOFT * eye.side_fade(points[..., 0])))

  # --- the ground: as the message has the road, or without one from the model's own lines and edges ------------------
  def _road_union(self, canvas, eye, draw) -> None:
    """All ground that draw puts on the canvas as one: where several of it lie over each other there is no more than the most of
    them. It goes into the target's alpha first, of which the panel makes no use, and that says how much ground is painted."""
    field = rl.Rectangle(eye.left - 2.0, 0.0, eye.right - eye.left + 4.0, R.PANEL_H)
    canvas.draw()
    rl.rl_draw_render_batch_active()

    def blend(*factors) -> None:
      rl.rl_set_blend_factors_separate(*factors)
      rl.begin_blend_mode(rl.BlendMode.BLEND_CUSTOM_SEPARATE)
    keep = rl.RL_ZERO, rl.RL_ONE
    try:
      blend(*keep, rl.RL_ZERO, rl.RL_ZERO, rl.RL_FUNC_ADD, rl.RL_FUNC_ADD)
      rl.draw_rectangle_rec(field, rl.BLACK)
      blend(*keep, rl.RL_ONE, rl.RL_ONE, rl.RL_FUNC_ADD, rl.RL_MAX)
      draw()
      canvas.draw()
      blend(rl.RL_DST_ALPHA, rl.RL_ONE_MINUS_DST_ALPHA, rl.RL_ONE, rl.RL_ZERO, rl.RL_FUNC_ADD, rl.RL_FUNC_ADD)
      rl.draw_rectangle_rec(field, rl.Color(*R.ROAD, 255))
    finally:
      rl.end_blend_mode()

  def _road_all_ground(self, canvas, eye, view, state, middle, marks, told: float) -> None:
    if told < 1.0:
      left, right, _seen = R.road_sides(view, state, eye.grid)
      canvas.grid(*R.surface(eye, eye.project(eye.grid, left), eye.project(eye.grid, right), R.ROAD, eye.grid_fade * (1.0 - told) * R.ROAD_ALPHA))
    if middle is not None:
      self._road_told_ground(canvas, eye, middle, marks, told)
    for side in marks.roads.values():
      near, far, inner = side.seen(marks.now)
      alpha = side.shown * marks.amount
      canvas.grid(*R.ground_between(eye, near, far, alpha * side.told.fade))
      # on to the middle of our road: no gap at its side, and while the car turns, when it has no middle, none there
      canvas.grid(*R.ground_between(eye, np.stack([near[0], inner[0]]), np.stack([far[0], inner[1]]), np.full(2, alpha)))

  def _road_sides(self, canvas, eye, marks) -> None:
    """The kerbs of the roads that go off to a side, and the yellow lines in their middle."""
    lines, outs, seen, paint = [], [], [], []
    for side in marks.roads.values():
      near, far, _inner = side.seen(marks.now)
      alpha = side.shown * marks.amount * side.told.fade
      # to which side of the line as it runs the other one is
      right = 1.0 if float((R.normals(near[None])[0] * (far - near)).sum()) > 0.0 else -1.0
      lines += [near, far]
      outs += [-right, right]
      seen += [alpha, alpha]
      at = side.told.line_from
      if at < len(near) - 1:
        paint.append(((near[at:] + far[at:]) * 0.5, alpha[at:]))
    if marks.joined > 0.0 and len(lines) == 4:
      line = np.linspace(lines[1][0], lines[3][0], 17)
      way = R.normals(line[None])[0, 0] @ (lines[0][0] - lines[1][0])       # the near side of it is where the road is
      alpha = np.full((1, 17), marks.joined * min(seen[0][0], seen[2][0]))
      for points, tint in R.ground_kerbs(eye, line[None], np.array([-1.0 if way > 0.0 else 1.0]), alpha):
        canvas.grid(points, tint)
    for n in sorted({len(line) for line in lines}):
      mine = [i for i, line in enumerate(lines) if len(line) == n]
      for points, tint in R.ground_kerbs(eye, np.stack([lines[i] for i in mine]), np.array([outs[i] for i in mine]), np.stack([seen[i] for i in mine])):
        canvas.grid(points, tint)
    for p, alpha in paint:
      canvas.grid(*R.stroke(eye, p[None], eye.look.paint["yellow"], alpha[None] * eye.look.line_alpha, eye.look.line_m, R.LINE_MIN_PX))

  def _road_rims(self, eye, middle, marks) -> list[tuple[float, np.ndarray | float, np.ndarray | float]]:
    """Where our road reaches to on the left and on the right: (which side, metres to the right of the middle of our lane, how
    much of that end is known), the latter two one number or one for each row of the grid."""
    rims, shaped = [], bool(marks.courses())
    for place, out, kerb in zip(marks.sides, (-1.0, 1.0), marks.kerbs, strict=True):
      line = marks.lines.get(round(place))
      edge = line.edge * line.seen if line is not None else 0.0
      last = marks.rim(out > 0.0, eye.grid) if shaped and (kerb is None or kerb.shown < 1.0) else (place - 0.5) * marks.width
      off = last + out * R.EDGE_OUT_M * edge
      if kerb is not None:
        there, seen = out * middle.along(eye.grid, kerb.off), middle.along(eye.grid, kerb.seen)
        off, edge = off + (there - off) * kerb.shown, (edge + (seen - edge) * kerb.shown)[:, None]
      rims.append((out, off, edge))
    return rims

  def _road_told_ground(self, canvas, eye, middle, marks, amount: float) -> None:
    fade, rims, end = eye.grid_fade * R.ROAD_ALPHA * amount, self._road_rims(eye, middle, marks), marks.end_now()
    if end is not None:
      s = np.minimum(eye.grid, end[0])
      a, b = (R.on_ground(eye, np.stack(middle.beside(s, np.interp(s, eye.grid, np.broadcast_to(off, s.shape)))[:2], axis=-1)) for _out, off, _edge in rims)
      canvas.grid(*R.surface(eye, a, b, R.ROAD, eye.far_fade(s) * R.ROAD_ALPHA * amount))
      fade = fade * (1.0 - end[1] * (eye.grid > end[0]))
    sides = [middle.side(off, eye.grid) for _out, off, _edge in rims]
    canvas.grid(*R.surface(eye, eye.project(eye.grid, sides[0]), eye.project(eye.grid, sides[1]), R.ROAD, fade))
    for y, (out, _off, edge) in zip(sides, rims, strict=True):
      if np.min(edge) < 1.0:
        canvas.grid(*R.band(eye, y[:, None] + out * np.array([0.0, R.OPEN_SIDE_M]), R.ROAD, fade[:, None] * (1.0 - edge) * np.array([1.0, 0.0])))

  def _road_told_ends(self, canvas, eye, middle, marks, amount: float) -> None:
    """The kerbs, or the bands beside the last lines. Where a road goes off there are none: its own are there."""
    edges, shaped = [[], []], bool(marks.courses())
    for place, line in marks.lines.items():
      kerb = marks.kerbs[int(place > 0)]
      alpha = line.edge * line.seen * line.alpha * amount * (1.0 - (kerb.shown if kerb is not None else 0.0))
      if alpha > 0.0:
        edges[int(place > 0)].append(((place - 0.5) * marks.width, 1.0 if place > 0 else -1.0, alpha, (line, *line.past)))

    def beside(edges, s):
      """The last lines there: s places along the road, or L x R of them."""
      if not shaped:
        return [edge[:3] for edge in edges]
      out = []
      for off, side, alpha, looks in edges:
        aside, left = courses([look.course for look in looks], s + marks.now.travel, finest(eye, s))
        out += [(off + a, side, alpha * look.share * b) for look, a, b in zip(looks, aside, left, strict=True)]
      return out
    outs = np.array([-1.0, 1.0])
    gaps = [marks.open_now(mouths) for mouths in marks.mouths]
    if not gaps[0] and not gaps[1]:
      if edges[0] or edges[1]:
        canvas.grid(*R.road_edges(eye, middle, beside(edges[0] + edges[1], eye.grid)))
      known = [i for i in (0, 1) if marks.kerbs[i] is not None]
      if known:
        off = np.stack([outs[i] * middle.along(eye.grid, marks.kerbs[i].off) for i in known])
        alpha = np.stack([middle.along(eye.grid, marks.kerbs[i].seen) * marks.kerbs[i].shown * amount for i in known])
        for points, tint in R.kerbs(eye, middle, eye.grid[None], off, outs[known], alpha):
          canvas.grid(points, tint)
      return
    for i, kerb in enumerate(marks.kerbs):
      for s, share in R.cut_up(eye, without([(eye.near, R.FAR_M, 1.0)], gaps[i])):
        s = np.clip(s, s[:, 1:2], s[:, -2:-1])                    # no soft ends: another kerb goes on there
        seen = np.repeat(share[:, None], s.shape[1], axis=1)
        for off, out, alpha in beside(edges[i], s):
          each = zip(off, alpha, strict=True) if shaped else [(off, alpha)] * len(s)
          canvas.grid(*R.road_edges(eye, middle, [(a, out, b) for a, b in each], s, seen))
        if kerb is not None:
          alpha = middle.along(s, kerb.seen) * seen * (kerb.shown * amount)
          for points, tint in R.kerbs(eye, middle, s, outs[i] * middle.along(s, kerb.off), np.full(len(s), outs[i]), alpha):
            canvas.grid(points, tint)
    end = marks.end_now()
    if end is not None:                             # the far kerb of the road that ours meets there
      left, right = (np.interp(end[0], eye.grid, np.broadcast_to(off, eye.grid.shape)) for _out, off, _edge in self._road_rims(eye, middle, marks))
      line = np.stack(middle.beside(np.float64(end[0]), np.linspace(left, right, 17))[:2], axis=-1)
      for points, tint in R.ground_kerbs(eye, line[None], np.array([-1.0]), np.full((1, 17), end[1] * amount)):
        canvas.grid(points, tint)

  def _road_told_lines(self, canvas, eye, middle, marks, solid, dashed, amount: float) -> None:
    strands, told = [], marks.courses()
    for place, line in marks.lines.items():
      for look in (line, *line.past):
        at, alpha = (place - 0.5) * marks.width, line.seen * line.alpha * amount * eye.look.line_alpha * look.share
        whole, goes = sum(look.colors.values()), look is not line or line.told is None
        color, more = [sum(eye.look.paint[name][i] * share for name, share in look.colors.items()) / whole for i in range(3)], (look.course, goes)
        for style, share in look.styles.items():
          strands += [(at + off * R.DOUBLE_M, dashes, color, alpha * share, *(more if told else ())) for off, dashes in STRANDS[style]]

    def shape(mine, s, off, alpha, color):
      aside, left = courses([strand[4] for strand in mine], s + marks.now.travel, finest(eye, s))
      off = off + aside
      return off, joined(off, alpha * left, color, [strand[5] for strand in mine])
    if told:
      way = marks.now.travel
      solid = [(with_corners(one + way, told)[None] - way, share[None]) for s, seen in solid for one, share in zip(s, seen, strict=True)]
    for points, tint in R.road_lines(eye, middle, strands, solid, dashed, *([shape] if told else [])):
      canvas.grid(points, tint)

  def _road_ground(self, canvas, eye, view, state, amount: float, ground: bool = True) -> None:
    left, right, seen = R.road_sides(view, state, eye.grid)
    fade = eye.grid_fade * amount
    if ground:
      canvas.grid(*R.surface(eye, eye.project(eye.grid, left), eye.project(eye.grid, right), R.ROAD, fade * R.ROAD_ALPHA))
    if seen:
      opacity = max((o for _points, o in view.edges), default=0.0)
      for edge, out in ((left, -1.0), (right, 1.0)):
        canvas.grid(*R.band(eye, edge[:, None] + out * R.EDGE_ACROSS, R.EDGE, opacity * R.EDGE_ALPHA * fade[:, None] * R.EDGE_LIGHT))

  def _road_lines(self, canvas, eye, lanes, solid, dashed, amount: float) -> None:
    for dashes, runs in ((False, solid), (True, dashed)):
      mine = [(R.Way(points), opacity) for points, style, opacity in lanes if (style in ("dashed", "dash", "broken")) == dashes and opacity > 0.0]
      for x, seen in runs if mine else ():
        y = np.concatenate([way.at(x) for way, _opacity in mine])
        alpha = np.concatenate([seen * opacity for _way, opacity in mine]) * (eye.look.line_alpha * amount)
        canvas.grid(*R.ribbon(eye, np.tile(x, (len(mine), 1)), y, np.array([eye.look.paint["white"]], float), np.broadcast_to(alpha[:, None], y.shape)))

  def _road_shapes(self, canvas, eye, marks, layer, way) -> tuple[np.ndarray, np.ndarray] | None:
    """All marks in one go: the surfaces, and their soft edges a little outside. way: the one we are going to drive, drawn over
    them. What of them lies there comes back, to show through it."""
    if layer is None or not len(layer.shapes.points):
      return None
    shapes = layer.shapes
    world = shapes.points + layer.off[shapes.owner] + layer.gap * layer.left
    place = marks.now.seen(world)
    x = np.maximum(place[:, 0], eye.least)
    p = eye.project(x, place[:, 1])
    edge = p[:shapes.edge]
    d = edge[shapes.after] - edge[shapes.before]
    size = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)
    away = np.stack([d[:, 1], -d[:, 0]], axis=1) * (shapes.side * SOFT_PX / size)[:, None]
    base = np.array([paint_color(m, eye.look.paint) for m in layer.marks], float)
    alpha = marks.amount * layer.shown[shapes.owner] * base[shapes.owner, 3]
    alpha *= (1.0 - R.smooth(x, *MARKS_FAR_FADE)) * eye.side_fade(p[:, 0])
    colors = np.empty((len(p), 4))
    colors[:, :3] = base[shapes.owner, :3]
    colors[:, 3] = alpha * 255.0
    rim = colors[:shapes.edge].copy()
    rim[:, 3] = 0.0
    points = np.concatenate([p, edge + away])
    paint = np.concatenate([colors, rim])
    # Shapes.index counts the pushed out points from the end of all points
    canvas.add((points[shapes.index], paint[shapes.index]))
    if way is None:
      return None
    near = np.abs(way.at(place[:, 0]) - place[:, 1]) < eye.look.path_half_m + 0.1
    if not near.any():
      return None
    index = shapes.index.reshape(-1, 3)
    index = index[np.concatenate([near, near[:shapes.edge]])[index].any(axis=1)].reshape(-1)
    return points[index], paint[index] * (1.0, 1.0, 1.0, R.MARK_UNDER)

  def _road_path(self, canvas, eye, view, way: R.Way | None, dt: float, state, stop) -> None:
    if way is None:
      self.__dict__.pop("_road_path_end", None)
      return
    told = state.model_path
    wanted = min(R.PATH_MAX_M, max(R.PATH_MIN_M, float(R.steady_way(told).x[-1]))) if told else R.PATH_MIN_M
    lead = view.lead
    if lead is not None and abs(lead.lateral_m) < 1.8:
      wanted = min(wanted, max(R.PATH_MIN_M, lead.forward_m + R.FRONT_M + 1.0))    # it ends under the car we follow
    end = self.__dict__.get("_road_path_end")
    end = self.__dict__["_road_path_end"] = wanted if end is None else end + (wanted - end) * L2.ease(dt, 0.35)
    canvas.grid(*R.path_strip(eye, way, end, view.path_opacity, stop, self._road_way_paint(state)))

  # --- what stands on the road -------------------------------------------------------------------------------------
  def _road_things(self, canvas, eye, state, view, light: SignalView | None, marks) -> None:
    pal = L2.layout2_palette(True)
    things = []
    shadows, glows = [], []
    lanes = [R.Way(points) for points, _style, _opacity in view.lanes] if any(abs(car.heading_deg) >= L2.HEADING_MAX_DEG - 0.1 for car in view.cars) else []
    for car in view.cars:
      x = R.car_place(car.forward_m, car.lateral_m)
      right, ahead = R.car_direction(car, lanes)
      alpha, near = car.opacity, float(eye.side_fade(eye.project(x, car.lateral_m)[0])) * float(eye.far_fade(x) ** 0.5)
      if alpha * near <= 0.004:
        continue
      kind = car.kind if car.kind in CLAY_LENGTH_M else "car"
      half = L2.KIND_SIZE_M.get(kind, L2.KIND_SIZE_M["car"])[0] * 0.5 * R.CAR_SCALE
      length = CLAY_LENGTH_M[kind] * R.CAR_SCALE * 0.5
      middle = (x + abs(ahead) * length, car.lateral_m + (right if not car.oncoming else -right) * length, right, ahead, half, length)
      shadows.append((*middle, alpha * near))
      if car.glow > 0.0:
        glows.append((*middle, alpha * near * car.glow))
      things.append((x, "car", (car, kind, right, ahead, alpha, near)))
    if glows:
      canvas.grid(*R.shadow_rings(eye, glows, 0.62, pal.bsm[:3], 1.75))
    ego_middle = ((R.REAR_M + R.FRONT_M) * 0.5, 0.0, 0.0, 1.0, 0.98 * R.EGO_SCALE, 2.5)
    canvas.grid(*R.shadow_rings(eye, [*shadows, (*ego_middle, 1.0)], R.SHADOW))
    things.append((R.REAR_M, "ego", None))
    if light is not None:
      things.append((light.forward, "light", light))
    posts = marks.posts if marks is not None else None
    if posts is not None:
      place, alpha = R.post_order(eye, marks)
      seen = np.flatnonzero(alpha > 0.01)
      seen = seen[np.argsort(-place[seen, 0], kind="stable")]
      if len(seen):
        # their feet's shadows, then the posts themselves in runs between what else stands on the road
        canvas.add(R.post_shadows(eye, place[seen], alpha[seen]))
        where = place[seen, 0]
        points, colors = R.post_shapes(eye, place[seen], posts.height[seen], posts.striped[seen], alpha[seen])
        others = sorted((x for x, _name, _thing in things), reverse=True)
        ends = [int(np.searchsorted(-where, -x)) for x in others]
        first = 0
        for x, end in zip([*others, -1e3], [*ends, len(seen)], strict=True):
          if end > first:
            things.append((max(float(where[end - 1]), x + 1e-3), "posts", (points[first:end], colors[first:end])))
          first = max(first, end)
    clay = self.__dict__.get("_road_clay")
    if clay is None:
      clay = self.__dict__["_road_clay"] = ClayModels()
    lamps = self._l2_ego_lamp_levels(state, view)
    spill = L2D.EGO_LAMP_SPILL * max(lamps[0], lamps[2])
    k = R.FOCAL / R.EGO_BEHIND_M * R.EGO_SCALE       # our car's own contact shadow, and the red of its lamps on the road
    canvas.glow(R.CENTER_X, R.EGO_Y - 1.0, k * 1.10, 5.0, ((0.0, (0, 0, 0, 205)), (1.0, (0, 0, 0, 0))))
    if spill > 0.0:
      canvas.glow(R.CENTER_X, R.EGO_Y + k * 0.11, k * 1.3, k * 0.24, ((0.0, (*L2D.TAIL_LIGHT[:3], int(255 * spill))), (1.0, (*L2D.TAIL_LIGHT[:3], 0))))
    canvas.draw()
    rl.rl_draw_render_batch_active()
    for _x, name, thing in sorted(things, key=lambda item: -item[0]):
      if name == "car":
        car, kind, right, ahead, alpha, near = thing
        # towards the dark around the road it gets dark, not transparent: one would see into it
        color = eye.look.lead if car.lead else eye.look.car
        clay.draw(eye, kind, _x, car.lateral_m, right, ahead, [v * near for v in color], alpha * min(1.0, near * 5.0), car.oncoming)
      elif name == "light":
        self._road_light(canvas, eye, thing, view)
      elif name == "posts":
        canvas.grid(*thing)
        canvas.draw()
      else:
        self._road_ego(eye, state, clay, lamps)

  def _road_ego(self, eye, state, clay, lamps) -> None:
    sprites = self._road_ego_picture(state.ego_model)
    if sprites is None:
      self._road_clay_ego(eye, clay, lamps)
      return
    # layout 2's picture of our car, from its place and size there to ours
    size = R.FOCAL / R.EGO_BEHIND_M * R.EGO_SCALE / (L2.FOCAL / L2.EGO_DEPTH * L2.EGO_SPRITE_SCALE)
    _x, ground = L2.project_depth(0.0, L2.EGO_DEPTH)
    held = self.__dict__.get("_l2_sprites_now")
    self._l2_sprites_now = sprites
    rl.rl_push_matrix()
    rl.rl_translatef(R.CENTER_X, R.EGO_Y, 0.0)
    rl.rl_scalef(size, size, 1.0)
    rl.rl_translatef(-L2.SCENE_CENTER_X, -ground, 0.0)
    try:
      self._l2_sprite(0.0, L2.EGO_DEPTH, L2D.EGO_PAINT, 1.0, lamps=True, kind=L2.EGO_SPRITE_KIND, levels=lamps)
    finally:
      rl.rl_pop_matrix()
      self._l2_sprites_now = held

  def _road_clay_ego(self, eye, clay, lamps) -> None:
    clay.draw(eye, "car", R.REAR_M, 0.0, 0.0, 1.0, (255, 255, 255), 1.0, False)
    for side, level in ((-1.0, lamps[0]), (1.0, lamps[2])):
      if level > 0.0:
        x, y = eye.project(R.REAR_M, side * 0.66, 0.86)
        rl.draw_ellipse(int(x), int(y), 7.0, 2.4, rl.Color(255, 50, 44, int(255 * min(1.0, level))))

  def _road_ego_picture(self, model: str):
    """({"ego": frames}, textures) of our car alone: the other pictures of layout 2 are not needed here. None: no picture."""
    held = self.__dict__.get("_road_ego_held")
    if held is not None and held[0] == model:
      return held[1]
    self._close_road_ego()
    sprites = atlas = None
    try:
      frames = L2.load_ego_meta(model=model)
      if frames:
        loaded, atlas = L2D._l2_sprite_atlas(frames.values(), lamps_required=False)
        sprites = ({L2.EGO_SPRITE_KIND: frames}, loaded)
    except Exception as exc:
      print(f"Custom cluster: our car's picture is unavailable: {exc}")
    self.__dict__["_road_ego_held"] = (model, sprites, atlas)
    return sprites

  def _road_light(self, canvas, eye, light: SignalView, view) -> None:
    """A Korean traffic light: red, yellow and green side by side."""
    a = light.alpha
    # the turn pill, or the row of lanes, ends there; without one there is room above it when we stand nearer
    top = 117.0 if not eye.moves else 40.0 + 77.0 * L3.smoothstep(self.__dict__["_road_l3_view"].nav)
    cx, cy, w = R.signal_box(eye, light.forward, light.lateral, top, L3.NEXT_TAB_W * 0.5 * self._road_next_turn())
    h, r = w * 0.37, w * 0.125
    deep = max(1.5, w * 0.05)
    # its body: the back a little higher and further off, then the face with a light upper edge
    canvas.add(R.box(cx, cy - deep, w - deep * 1.2, h, h * 0.30, (30, 32, 36), a))
    canvas.add(R.box(cx, cy, w, h, h * 0.30, (52, 55, 61), a))
    canvas.add(R.box(cx, cy + 0.1, w - 1.6, h - 1.7, h * 0.27, (20, 21, 24), a))
    for i, lamp in enumerate(R.LAMPS):
      x, on = cx + (i - 1) * w * 0.305, light.lamps[i]
      dim = tuple(v * 0.16 + 14 for v in lamp)
      canvas.glow(x, cy, r, r, ((0.0, (*dim, 255)), (0.86, (*dim, 255)), (1.0, (*dim, 0))), a)
      if on > 0.0:
        hot = tuple(v + (255 - v) * 0.45 for v in lamp)
        canvas.glow(x, cy, r * 3.1, r * 3.1, ((0.0, (*lamp, 150)), (0.34, (*lamp, 92)), (1.0, (*lamp, 0))), a * on)
        canvas.glow(x, cy, r, r, ((0.0, (*hot, 255)), (0.5, (*lamp, 255)), (0.88, (*lamp, 255)), (1.0, (*lamp, 0))), a * on)
      # the hood over it
      canvas.glow(x, cy - r * 0.2, r * 1.16, r * 1.08, ((0.80, (12, 13, 15, 0)), (0.9, (8, 9, 11, 235)), (1.0, (8, 9, 11, 0))), a, 188.0, 352.0)
    canvas.draw()
    if light.seconds > 0:
      self._l3_text(str(light.seconds), cx + w * 0.5 + 7.0, cy, 20.0, L3.with_alpha(L3.WHITE, a), "semibold_num", anchor="left")

  def _road_next_turn(self) -> float:
    """1 while the turn after the next one hangs under the turn pill."""
    view = self.__dict__.get("_road_l3_view")
    pill, has_next, _beside = self._l3_turn_room(view) if view is not None else (0.0, False, 0.0)
    return pill if has_next else 0.0

  # --- resources -----------------------------------------------------------------------------------------------------
  def _close_road_ego(self) -> None:
    held = self.__dict__.pop("_road_ego_held", None)
    if held is not None and held[2] is not None:
      rl.unload_texture(held[2])

  def _close_road(self) -> None:
    self._close_road_ego()
    for name in ("_road_canvas", "_road_clay"):
      held = self.__dict__.pop(name, None)
      if held is not None:
        held.close()
    self._ffsd_close()
    for name in ("_road_marks", "_road_last", "_road_path_end", "_road_l3_view"):
      self.__dict__.pop(name, None)


def finest(eye, s: np.ndarray) -> np.ndarray:
  """Over how many metres along the road something may change there at least: a pixel or two."""
  return 0.25 * np.interp(s, eye.grid, np.gradient(eye.grid))


def unseen_lines(lanes, middle: R.Middle, marks: RoadMarksView) -> list:
  """The lines beside us that the message does not have, because the picture did not show them, as the model sees them: only
  where it is sure of one. [(points, style, opacity)]"""
  out = []
  for place in (0, 1):
    line = marks.lines.get(place)
    missing = 1.0 - (line.seen if line is not None else 0.0)
    if missing > 0.0 and marks.courses():            # another one may run there before it bends to its place
      missing = min(missing, 1.0 - marks.seen_at(place, OWN_LINE_M))
    if missing <= 0.0:
      continue
    want = float(np.interp(OWN_LINE_M, R.GRID, middle.side((place - 0.5) * marks.width)))
    near = min(((abs((L2.lateral_at(points, OWN_LINE_M) or 0.0) - want), points, style, opacity) for points, style, opacity in lanes),
               key=lambda own: own[0], default=None)
    if near is not None and near[0] < OWN_LINE_OFF_M:
      out.append((near[1], near[2], near[3] * missing))
  return out


def paint_color(mark, paint=R.PAINT) -> tuple[float, float, float, float]:
  return (*paint.get(mark.color, paint["white"]), R.MARK_ALPHA * FAINT.get(mark.kind, 1.0))
