#!/usr/bin/env python3
"""Make HUD layout 2/3's ego sprite (the user's white 2023 Traverse Redline seen from behind) from a rendered or
generated picture of the car on a transparent background.

The picture is cut to the car, scaled so its full width (mirror to mirror) is --width-m metres at PPM px per metre,
and written to assets/layout2_vehicles/ego_traverse.png with meta_ego.txt (width height anchorX anchorY pxPerMetre).
The anchor is the bottom centre of the car (the tyres on the ground), which the scene puts on the ego's ground point;
--anchor-up moves it up by that many pixels of the output when the picture shows ground below the tyres.
A picture without transparency is keyed out from its corner colour (a plain studio background). Only the largest
opaque piece is kept, so a generator's corner mark or a stray speck does not widen the frame.

  python3 openpilot/selfdrive/carrot/cluster/tools/gen_layout2_ego_sprite.py <picture.png> [--width-m 2.2]
(needs Pillow, numpy and scipy)
"""
import argparse
import os

import numpy as np
from PIL import Image
from scipy import ndimage

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "layout2_vehicles")
PPM = 160.0   # twice the scene's ~85 px/m at the ego (mipmapped when drawn)


def with_alpha(image: Image.Image, tolerance: float) -> Image.Image:
  """The picture with an alpha channel: its own, or one keyed from the corner colour with a soft edge."""
  rgba = image.convert("RGBA")
  a = np.asarray(rgba)[..., 3]
  if a.min() < 250:
    return rgba
  rgb = np.asarray(rgba)[..., :3].astype(np.float32)
  corners = np.concatenate([rgb[:8, :8].reshape(-1, 3), rgb[:8, -8:].reshape(-1, 3), rgb[-8:, :8].reshape(-1, 3),
                            rgb[-8:, -8:].reshape(-1, 3)])
  dist = np.linalg.norm(rgb - np.median(corners, axis=0), axis=2)
  alpha = np.clip((dist - tolerance) / tolerance, 0.0, 1.0)
  out = np.dstack([rgb, alpha * 255.0]).astype(np.uint8)
  return Image.fromarray(out, "RGBA")


def main() -> None:
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  ap.add_argument("picture")
  ap.add_argument("--width-m", type=float, default=2.2, help="the car's width in the picture, mirrors included")
  ap.add_argument("--anchor-up", type=float, default=0.0, help="output pixels from the car's bottom to the anchor")
  ap.add_argument("--key-tolerance", type=float, default=18.0)
  ap.add_argument("--out", default=OUT)
  args = ap.parse_args()

  image = with_alpha(Image.open(args.picture), args.key_tolerance)
  pixels = np.array(image)
  labels, count = ndimage.label(pixels[..., 3] > 8)
  if count > 1:
    sizes = ndimage.sum(np.ones_like(labels), labels, range(1, count + 1))
    pixels[..., 3][labels != 1 + int(np.argmax(sizes))] = 0
    image = Image.fromarray(pixels, "RGBA")
  alpha = pixels[..., 3]
  ys, xs = np.nonzero(alpha > 8)
  x0, x1, y0, y1 = xs.min(), xs.max() + 1, ys.min(), ys.max() + 1
  car = image.crop((int(x0), int(y0), int(x1), int(y1)))
  scale = args.width_m * PPM / car.width
  size = (max(1, round(car.width * scale)), max(1, round(car.height * scale)))
  # resize premultiplied so the transparent background does not bleed into the edge
  car = car.convert("RGBa").resize(size, Image.Resampling.LANCZOS).convert("RGBA")
  os.makedirs(args.out, exist_ok=True)
  car.save(os.path.join(args.out, "ego_traverse.png"), optimize=True)
  ax, ay = size[0] * 0.5, size[1] - args.anchor_up
  with open(os.path.join(args.out, "meta_ego.txt"), "w", encoding="utf-8") as f:
    f.write("# width height anchorX anchorY pxPerMetre  (the ego: a white 2023 Traverse Redline from behind)\n")
    f.write(f"{size[0]} {size[1]} {ax:.1f} {ay:.1f} {PPM:.1f}\n")
  print(f"ego_traverse.png {size[0]}x{size[1]}, anchor ({ax:.1f}, {ay:.1f}), {PPM:.0f} px/m")


if __name__ == "__main__":
  main()
