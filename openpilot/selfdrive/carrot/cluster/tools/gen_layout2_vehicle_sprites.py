#!/usr/bin/env python3
"""Render HUD layout 2's road users (car, truck, motorcycle, pedestrian) as sprites.

Each one is built from a generated three-view sheet (tools/vehicle_sheet_model.py, 2026-12-12; until then the Navdy
HUD's own simple shapes were used) and rendered with the Navdy vehicle renderer (navdy_vehicle_render.py). The
layout-2 road scene looks down from 3.9 m and compresses distance by 0.3, so each model is squashed to 0.3 of its
length and rendered at four elevations (the scene picks the nearest for each car's distance) and 17 yaws (-32..32 deg
in 4 deg steps; negative = the car is left of us and we see its right side, as in the Navdy payload). Each frame is
cropped tight; meta.txt (meta_{kind}.txt) gives its size and the ground point under the rear centre (a pedestrian:
under its middle), so a road user is placed by that point at the scene's own scale. Lamp masks are separate white
images, tinted when drawn. Grey is brightened so a draw tint can reach near-white paint.

The scene's camera looks straight ahead, so a car off to one side drives parallel to us and is only seen from the
side: its rear stays level and square to us. The frames are rendered that way (an oblique view, the car not turned):
turning the car on the spot under a camera that looks down had tilted its rear by up to 8 degrees.

  python3 openpilot/selfdrive/carrot/cluster/tools/gen_layout2_vehicle_sprites.py --kinds car,truck,moto,ped
(needs numpy, scipy and Pillow; a few minutes on 8 cores). Without --kinds only the car is rendered.
"""
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from PIL import Image, ImageFilter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import navdy_vehicle_render as nvr
import vehicle_sheet_model as vsm

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "layout2_vehicles")
PPM = 96.0           # px per metre: a little above a car beside us on screen (~82 px/m), kept low for GPU memory
# Lit like the ego picture and the road (gen_layout2_ego_sprite.py): from above and a little from behind us, so the
# roof is the brightest, the rear face a little darker down to the bumper and the sides darker still; no side light.
LIGHT = (0.0, 0.85, -0.53)
AMBIENT = (0.34, 0.55, 0.25)
# The sheets are already painted and shaded as matt models: a little more depth (glass, tyres, trim darker), and
# almost no highlight (a strong one on the slanted rear glass washed it out to white)
TONE = (16.0, 214.0)
CONTRAST = 1.3
GLOSS = (0.06, 0.04)
SS = 3
ELEVATIONS = (5, 11, 18, 27)
YAWS = tuple(range(-32, 33, 4))
KZ = 0.3             # the scene compresses distance by 0.3 (cluster_layout2.Z_SCALE), so the road user's length too
BRIGHTEN = 1.22
_MODELS = {}


def model(kind):
  """The kind's sheet model, squashed by KZ (built once per process)."""
  if kind not in _MODELS:
    m = vsm.SheetModel(kind, kz=KZ)
    nvr.MODELS[f"{kind}_sheet"] = (m.parts, m.mat, None, m.height)
    _MODELS[kind] = m
  return _MODELS[kind]


def kind_bounds(kind, elev, yaw):
  """Picture-plane bounds of an oblique frame (generous; the frame is cropped tight afterwards): a point (x, y, z)
  of the squashed model lands at (x - z tan(yaw), y + z tan(elev))."""
  m = model(kind)
  te, tx = math.tan(math.radians(elev)), abs(math.tan(math.radians(yaw)))
  reach = (abs(m.z_rear) + 0.15) * KZ
  half = m.width / 2.0 + 0.1
  return (-half - reach * tx, half + reach * tx, -reach * te - 0.12, m.height + reach * te + 0.12)


def frame(job):
  kind, ei, elev, yi, yaw = job
  b = kind_bounds(kind, elev, yaw)
  im, lm = nvr.render(f"{kind}_sheet", ppm=PPM, ss=SS, elev=elev, yaw=yaw, bounds=b, oblique=True, light=LIGHT,
                      ambient=AMBIENT, tone=TONE, contrast=CONTRAST, gloss=GLOSS)
  rear = model(kind).anchor_z * KZ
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
      f.write(f"# elevIndex elevDeg yawIndex yawDeg width height anchorX anchorY pxPerMetre  ({kind}, layout 2)\n")
      f.write("\n".join(lines) + "\n")
    print(kind, len(lines), "frames")
