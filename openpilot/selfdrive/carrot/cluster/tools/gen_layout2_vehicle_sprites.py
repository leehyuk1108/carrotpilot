#!/usr/bin/env python3
"""Render HUD layout 2's vehicle sprites with the Navdy vehicle renderer (navdy_vehicle_render.py).

The layout-2 road scene looks down from 3.9 m and compresses distance by 0.3, so the Navdy car is squashed to 0.3 of
its length and rendered at four elevations (the scene picks the nearest for each car's distance) and 17 yaws
(-32..32 deg in 4 deg steps; negative = the car is left of us and we see
its right side, as in the Navdy payload). Each frame is cropped tight; meta.txt gives its size and the ground point
under the rear centre, so a car is placed by that point at the scene's own scale. Lamp masks are separate white
images, tinted when drawn. Grey is brightened so a draw tint can reach near-white paint.

The scene's camera looks straight ahead, so a car off to one side drives parallel to us and is only seen from the
side: its rear stays level and square to us. The frames are rendered that way (an oblique view, the car not turned;
2026-12-12): turning the car on the spot under a camera that looks down had tilted its rear by up to 8 degrees, so
cars in the next lanes looked as if they leaned over.

  python3 openpilot/selfdrive/carrot/cluster/tools/gen_layout2_vehicle_sprites.py
(needs numpy and Pillow; about two minutes a kind on 8 cores)

The camera tells cars, trucks, motorcycles and pedestrians apart, so the same renderer's truck, moto and ped are
rendered too (2026-12-01): `--kinds truck,moto,ped` writes {kind}_e*_y*.png and meta_{kind}.txt beside the car's
files, anchored at the rear centre on the ground (a pedestrian at its feet). Without --kinds only the car is rendered.
"""
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from PIL import Image, ImageFilter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import navdy_vehicle_render as nvr

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "layout2_vehicles")
PPM = 96.0           # px per metre: a little above a car beside us on screen (~82 px/m), kept low for GPU memory
# Lit like the ego picture and the road (gen_layout2_ego_sprite.py): from above and a little from behind us, so the
# roof is the brightest, the rear face a little darker down to the bumper and the sides darker still; no side light.
LIGHT = (0.0, 0.85, -0.53)
AMBIENT = (0.34, 0.55, 0.25)
# and with the picture's depth: glass, tyres and the lower trim go near black as on the ego, the paint stays light
TONE = (16.0, 214.0)
CONTRAST = 1.6
SS = 3
ELEVATIONS = (5, 11, 18, 27)
YAWS = tuple(range(-32, 33, 4))
KZ = 0.3             # the scene compresses distance by 0.3 (cluster_layout2.Z_SCALE), so the car's length is too
REAR = -2.30 * KZ    # model z of the car's rear, after the squash
BRIGHTEN = 1.22
# per kind: rear z (the anchor), and generous frame bounds (the frame is cropped tight afterwards): half width, the
# highest point (height, z) and a z below the lowest rear point; model z before the squash (KZ)
KINDS = {
  "car": dict(rear=-2.30, half=1.6, top=(1.55, 1.7), back=-2.45),
  "truck": dict(rear=-2.97, half=2.0, top=(3.35, 4.6), back=-4.6),
  "moto": dict(rear=-0.97, half=0.8, top=(1.82, 1.4), back=-1.6),
  "ped": dict(rear=0.0, half=0.6, top=(1.78, 1.0), back=-1.0),
}


def _squashed_parts(px, py, pz):
  parts, dist = nvr.car_parts(px, py, pz / KZ)
  return {k: v * KZ for k, v in parts.items()}, dist * KZ  # scaled distances stay safe for the ray march


def _squashed_mat(name, x, y, z, nx, ny, nz):
  return nvr.car_mat(name, x, y, z / KZ, nx, ny, nz)


nvr.MODELS["car_l2"] = (_squashed_parts, _squashed_mat, nvr.MODELS["car"][2], nvr.MODELS["car"][3])


def _squash(kind):
  parts_fn, mat_fn, b, h = nvr.MODELS[kind]

  def parts(px, py, pz):
    d, dist = parts_fn(px, py, pz / KZ)
    return {k: v * KZ for k, v in d.items()}, dist * KZ

  return parts, (lambda name, x, y, z, nx, ny, nz: mat_fn(name, x, y, z / KZ, nx, ny, nz)), b, h


for _kind in ("truck", "moto", "ped"):
  nvr.MODELS[f"{_kind}_l2"] = _squash(_kind)


def kind_bounds(kind, elev, yaw):
  """Picture-plane bounds of an oblique frame: a point (x, y, z) of the squashed model lands at
  (x - z tan(yaw), y + z tan(elev))."""
  k, te, tx = KINDS[kind], math.tan(math.radians(elev)), abs(math.tan(math.radians(yaw)))
  height, top_z = k["top"]
  shift = max(abs(k["back"]), top_z) * KZ * tx
  return (-k["half"] - shift, k["half"] + shift, k["back"] * KZ * te - 0.12, height + top_z * KZ * te + 0.12)


def frame(job):
  kind, ei, elev, yi, yaw = job
  b = kind_bounds(kind, elev, yaw)
  im, lm = nvr.render(f"{kind}_l2", ppm=PPM, ss=SS, elev=elev, yaw=yaw, bounds=b, oblique=True, light=LIGHT,
                      ambient=AMBIENT, tone=TONE, contrast=CONTRAST)
  rear = REAR if kind == "car" else KINDS[kind]["rear"] * KZ
  sx, sy = -rear * math.tan(math.radians(yaw)), rear * math.tan(math.radians(elev))
  axp, ayp = (sx - b[0]) * PPM, (b[3] - sy) * PPM
  mask = np.asarray(lm).astype(float)
  if mask.max() > 0:
    glow = np.asarray(Image.fromarray(mask.astype(np.uint8)).filter(ImageFilter.GaussianBlur(2.0 * PPM / 80.0))).astype(float)
    mask = np.maximum(mask, np.clip(glow * 1.6, 0, 255))
  rgba = np.asarray(im).astype(float)
  rgba[:, :, :3] = np.clip(rgba[:, :, :3] * BRIGHTEN, 0, 255)
  im = Image.fromarray(rgba.astype(np.uint8), "RGBA")
  alpha = rgba[:, :, 3]
  ys, xs = np.nonzero((alpha > 0) | (mask > 8))
  pad = 2
  x0, x1 = max(0, xs.min() - pad), min(im.width, xs.max() + 1 + pad)
  y0, y1 = max(0, ys.min() - pad), min(im.height, ys.max() + 1 + pad)
  name = f"{kind}_e{ei}_y{yi:02d}"
  im.crop((x0, y0, x1, y1)).save(os.path.join(OUT, name + ".png"), optimize=True)
  m = Image.fromarray(mask.astype(np.uint8)).crop((x0, y0, x1, y1))
  white = Image.new("RGBA", m.size, (255, 255, 255, 0))
  white.putalpha(m)
  white.save(os.path.join(OUT, name + "_lamp.png"), optimize=True)
  return f"{ei} {elev} {yi} {yaw} {x1 - x0} {y1 - y0} {axp - x0:.1f} {ayp - y0:.1f} {PPM:.1f}"


if __name__ == "__main__":
  kinds = ["car"]
  if "--kinds" in sys.argv:
    kinds = [k for k in sys.argv[sys.argv.index("--kinds") + 1].split(",") if k]
  os.makedirs(OUT, exist_ok=True)
  for kind in kinds:
    jobs = [(kind, ei, elev, yi, yaw) for ei, elev in enumerate(ELEVATIONS) for yi, yaw in enumerate(YAWS)]
    with ProcessPoolExecutor() as pool:
      lines = list(pool.map(frame, jobs))
    with open(os.path.join(OUT, "meta.txt" if kind == "car" else f"meta_{kind}.txt"), "w") as f:
      f.write(f"# elevIndex elevDeg yawIndex yawDeg width height anchorX anchorY pxPerMetre  (Navdy {kind}, layout 2)\n")
      f.write("\n".join(lines) + "\n")
    print(kind, len(lines), "frames")
