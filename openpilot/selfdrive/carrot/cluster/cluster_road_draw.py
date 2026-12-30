"""What the HLV cluster's road (cluster_ffsd_draw.py) is drawn with, mixed into ClusterUiRenderer, and what happens when it cannot
be: layout 2's road is there for a while instead.

All flat things go to the GPU in a few calls (cluster_ar_draw.Canvas). The road users are clay models: their corners stay on
the GPU, the projection does the rest, and the render target has a depth buffer for them.
"""
from __future__ import annotations

import math
import traceback
from pathlib import Path

import numpy as np
import pyray as rl

try:
  import cluster_layout3 as L3
  import cluster_road as R
  from cluster_ar_draw import Canvas
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_road as R
  from openpilot.selfdrive.carrot.cluster.cluster_ar_draw import Canvas

CLAY = Path(__file__).resolve().parent / "assets" / "clay_vehicles.npz"
CLAY_LENGTH_M = {"car": 4.12, "truck": 5.01, "moto": 2.0, "ped": 0.3}
RETRY_S = 10.0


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
  """The road users' models; one is made ready when it is first seen."""

  def __init__(self) -> None:
    with np.load(CLAY) as f:
      self.data = {name: f[name] for name in f.files}
    self.kinds = {name.split("_")[0] for name in self.data}
    self.meshes: dict[str, object] = {}
    self.material = None

  def _mesh(self, kind: str):
    held = self.meshes.get(kind)
    if held is None:
      points = (self.data[f"{kind}_points"].astype(np.float32) * (float(self.data[f"{kind}_scale"]) / 32767.0)).astype(np.float32)
      color = np.full((len(points), 4), 255, np.uint8)
      color[:, :3] = self.data[f"{kind}_light"][:, None]
      held = self.meshes[kind] = upload(points, color, self.data[f"{kind}_quads"][:, [0, 1, 2, 0, 2, 3]].reshape(-1).astype(np.uint16))
    return held

  def draw(self, eye: R.Eye, kind: str, x: float, y: float, right: float, ahead: float, color, alpha: float, by_front: bool,
           scale: float = R.CAR_SCALE) -> None:
    if kind not in self.kinds:
      kind = "car"
    if self.material is None:
      self.material = rl.load_material_default()
    held = self._mesh(kind)
    self.material.maps[0].color = rl.Color(*(int(v) for v in color), int(round(255 * alpha)))
    matrix = rl.Matrix(*eye.matrix(x, y, right, ahead, scale, CLAY_LENGTH_M[kind] if by_front else 0.0))
    draw_deep([(held[0], self.material)], matrix, alpha < 1.0)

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
      self._ffsd_scene(state, view)
    except Exception:
      print(f"HLV cluster road failed, drawing layout 2's for {RETRY_S:.0f} s:\n{traceback.format_exc()}", flush=True)
      self._close_road()
      self.__dict__["_road_off_until"] = now + RETRY_S
      return False
    return True

  def _road_canvas_held(self) -> Canvas:
    """What the road is drawn with."""
    canvas = self.__dict__.get("_road_canvas")
    if canvas is None:
      canvas = self.__dict__["_road_canvas"] = Canvas()
    return canvas

  def _road_way_paint(self, state):
    """The color of our way."""
    held = self.__dict__.get("_road_way_held")
    if held is None:
      held = self.__dict__["_road_way_held"] = R.WayPaint()
    return held.update(L3.way_kind(state), self._l2_now())

  def _road_clay_ego(self, eye, clay, lamps) -> None:
    clay.draw(eye, "car", R.REAR_M, 0.0, 0.0, 1.0, (255, 255, 255), 1.0, False)
    for side, level in ((-1.0, lamps[0]), (1.0, lamps[2])):
      if level > 0.0:
        x, y = eye.project(R.REAR_M, side * 0.66, 0.86)
        rl.draw_ellipse(int(x), int(y), 7.0, 2.4, rl.Color(255, 50, 44, int(255 * min(1.0, level))))

  def _close_road(self) -> None:
    for name in ("_road_canvas", "_road_clay"):
      held = self.__dict__.pop(name, None)
      if held is not None:
        held.close()
    self._ffsd_close()
    self.__dict__.pop("_road_l3_view", None)
