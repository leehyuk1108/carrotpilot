#!/usr/bin/env python3
"""Road users as matt clay models for the HLV cluster's road (cluster_road_draw.py), ClusterHudDisplayMode 5.

The same models as layout 2's sprites (vehicle_sheet_model.py), here at their full length and as triangles: that road is
seen in true perspective from high behind the car, where a car's whole length shows. A vertex holds its place and one
brightness: light from above and a little from behind us, the corners that see less of the sky darker, glass and tyres a
little darker than the body. The colour comes from the scene.

  python3 openpilot/selfdrive/carrot/cluster/tools/gen_clay_vehicles.py
(needs numpy, scipy and Pillow; under a minute). Writes assets/clay_vehicles.npz.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vehicle_sheet_model as vsm

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "clay_vehicles.npz")
CELL_M = {"car": 0.062, "truck": 0.085, "moto": 0.045, "ped": 0.045}
LIGHT = np.array([0.10, 0.88, -0.46])      # x right, y up, z ahead
SKY, SUN = 0.50, 0.58
GLASS, TYRE = 0.60, 0.50                   # of the body's brightness
STEP = 1.0 / 32767.0


def nets(value, origin, cell):
  """Surface nets: one point in every cell that the surface crosses, one quad around every grid edge it crosses."""
  inside = value < 0.0
  corners = np.stack([value[i:value.shape[0] - 1 + i, j:value.shape[1] - 1 + j, k:value.shape[2] - 1 + k]
                      for i in (0, 1) for j in (0, 1) for k in (0, 1)], axis=-1)
  sign = corners < 0.0
  crossed = sign.any(axis=-1) & ~sign.all(axis=-1)
  places = np.array([(i, j, k) for i in (0, 1) for j in (0, 1) for k in (0, 1)], float)
  edges = [(a, b) for a in range(8) for b in range(a + 1, 8) if np.abs(places[a] - places[b]).sum() == 1]
  v = corners[crossed]
  total, count = np.zeros((len(v), 3)), np.zeros(len(v))
  for a, b in edges:
    cut = (v[:, a] < 0.0) != (v[:, b] < 0.0)
    t = v[cut, a] / (v[cut, a] - v[cut, b])
    total[cut] += places[a] + (places[b] - places[a]) * t[:, None]
    count[cut] += 1
  points = origin + (np.argwhere(crossed) + total / count[:, None]) * cell
  number = np.full(crossed.shape, -1)
  number[crossed] = np.arange(len(points))
  quads = []
  for axis in range(3):
    a = np.moveaxis(inside, axis, 0)
    change = a[:-1] != a[1:]
    n = np.moveaxis(number, axis, 0)
    i, j, k = np.nonzero(change[:, 1:-1, 1:-1])
    j, k = j + 1, k + 1
    quad = np.stack([n[i, j - 1, k - 1], n[i, j, k - 1], n[i, j, k], n[i, j - 1, k]], axis=1)
    flip = a[:-1][i, j, k] ^ (axis == 1)
    quad[~flip] = quad[~flip][:, ::-1]
    quads.append(quad)
  return points, np.concatenate(quads)


def clay(kind):
  model, cell = vsm.SheetModel(kind), CELL_M[kind]

  def distance(p):
    return model._hull(p[..., 0], p[..., 1], p[..., 2])
  low = np.array([-model.width / 2.0, 0.0, -model.length / 2.0]) - 2.5 * cell
  size = np.ceil((np.array([model.width, model.height, model.length]) + 5.0 * cell) / cell).astype(int) + 1
  grid = np.stack(np.meshgrid(*(np.arange(n) * cell for n in size), indexing="ij"), axis=-1) + low
  points, quads = nets(distance(grid), low, cell)
  # normals over a wide step: clay has no sharp creases
  e = cell * 0.8
  normal = np.stack([distance(points + d) - distance(points - d) for d in np.eye(3) * e], axis=1)
  normal /= np.maximum(np.linalg.norm(normal, axis=1), 1e-9)[:, None]
  a, b, c, d = (points[quads[:, i]] for i in range(4))
  inward = np.einsum("ij,ij->i", np.cross(c - a, d - b), normal[quads].mean(axis=1)) < 0.0
  quads[inward] = quads[inward][:, ::-1]
  # what is close around a point takes the sky's light from it
  open_sky = np.ones(len(points))
  for reach in (0.08, 0.16, 0.32):
    open_sky -= 0.30 * np.clip(1.0 - distance(points + (normal + (0.0, 0.5, 0.0)) * reach) / reach, 0.0, 1.0)
  ground = np.clip(points[:, 1] / 0.55, 0.0, 1.0)
  light = SKY * (0.62 + 0.38 * normal[:, 1]) * np.clip(open_sky, 0.25, 1.0) * (0.55 + 0.45 * ground)
  light += SUN * np.maximum(normal @ (LIGHT / np.linalg.norm(LIGHT)), 0.0) * np.clip(open_sky + 0.2, 0.4, 1.0)
  albedo, _, _, lamp = model.mat("hull", *points.T, *normal.T)
  dark = np.clip((0.62 - albedo / 0.8) / 0.22, 0.0, 1.0)
  wheel = points[:, 1] < 0.42
  light *= np.where(lamp, 0.92, 1.0 - dark * np.where(wheel, 1.0 - TYRE, 1.0 - GLASS))
  # nobody sees it from below
  down = normal[quads].mean(axis=1)[:, 1] < -0.55
  quads = quads[~(down & (points[quads].mean(axis=1)[:, 1] < 0.6 * model.height))]
  used, quads = np.unique(quads, return_inverse=True)
  quads = quads.reshape(-1, 4)
  points, light = points[used], light[used]
  points[:, 2] -= model.anchor_z                       # from its rear (a person: its middle) forward
  scale = float(np.abs(points).max())
  print(f"{kind}: {len(points)} points, {len(quads)} quads, brightness {light.min():.2f} .. {light.max():.2f}, "
        f"{model.width:.2f} x {model.height:.2f} x {model.length:.2f} m")
  return {f"{kind}_points": np.round(points / scale / STEP).astype(np.int16), f"{kind}_scale": np.float32(scale),
          f"{kind}_light": np.round(np.clip(light, 0.0, 1.0) * 255.0).astype(np.uint8), f"{kind}_quads": quads.astype(np.uint16)}


if __name__ == "__main__":
  out = {}
  for name in CELL_M:
    out.update(clay(name))
  np.savez_compressed(OUT, **out)
  print(os.path.getsize(OUT) // 1024, "KB")
