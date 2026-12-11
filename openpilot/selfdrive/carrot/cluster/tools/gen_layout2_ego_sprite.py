#!/usr/bin/env python3
"""Make HUD layout 2/3's ego sprite (the user's white 2023 Traverse Redline seen from behind) from a rendered or
generated picture of the car on a transparent background.

The picture is cut to the car, scaled so its full width (mirror to mirror) is --width-m metres at PPM px per metre,
and written to assets/layout2_vehicles/ego_traverse.png with meta_ego.txt (width height anchorX anchorY pxPerMetre).
The anchor is the bottom centre of the car (the tyres on the ground), which the scene puts on the ego's ground point;
--anchor-up moves it up by that many pixels of the output when the picture shows ground below the tyres.
A picture without transparency is keyed out from its corner colour (a plain studio background). Only the largest
opaque piece is kept, so a generator's corner mark or a stray speck does not widen the frame.

The picture is then lit for the cluster's night scene, as a car render in a dark cluster is (--raw keeps it as is):
a studio picture is lit from the front, so its rear face glares like a sticker on the dark road. The roof keeps its
light, the rear face is shaded down to the bumper with the night's cool tint. The two tail lamps and the high stop
lamp (the red piece in the middle above them) are cut out into ego_traverse_lamp.png, a white mask with a soft bloom
that the scene adds on in tail-light red as the car lights them (left and right lamps: tail, brake and the red North
American turn signals; the middle one: brake only), and their lenses in the body are turned off (dark smoked red).
The reflectors stay in the body. The detail and the angle are kept.

  python3 openpilot/selfdrive/carrot/cluster/tools/gen_layout2_ego_sprite.py <picture.png> [--width-m 2.2]
(needs Pillow, numpy and scipy)
"""
import argparse
import os

import numpy as np
from PIL import Image, ImageFilter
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


ROOF_LIGHT = 1.0        # the roof faces the sky: it keeps the picture's light
FACE_LIGHT = (0.90, 0.62)  # the rear face, shaded from under the spoiler down to the bumper
SHADE_TINT = np.array([0.94, 0.97, 1.03], np.float32)  # the night's cool ambient where it is shaded most
LAMP_BLOOM = (5.0, 0.55)   # the lamp glow: blur radius in px and its strength
LENS_OFF = np.array([0.30, 0.19, 0.21], np.float32)  # an unlit lamp lens: the lit red picture darkened to smoked red


def roof_rows(pixels: np.ndarray) -> int:
  """The rows of the roof: down to the rear window, the first dark row of the middle band below the top tenth."""
  h, w = pixels.shape[:2]
  band = pixels[:, int(w * 0.4):int(w * 0.6)].astype(np.float32)
  lum = band[..., :3].mean(axis=2)
  solid = band[..., 3] > 128
  for y in range(int(h * 0.1), int(h * 0.6)):
    if solid[y].any() and lum[y][solid[y]].mean() < 80:
      return y
  return 0


def hud_style(car: Image.Image) -> tuple[Image.Image, Image.Image]:
  """(body, lamp mask): the scaled car lit for the night scene, and its two tail lamps as a white glowing mask."""
  pixels = np.asarray(car).astype(np.float32)
  alpha = pixels[..., 3]
  h, w = alpha.shape
  flat = np.asarray(Image.fromarray(pixels[..., :3].astype(np.uint8)).filter(ImageFilter.MedianFilter(3)))
  flat = flat.astype(np.float32)
  r, g, b = flat[..., 0], flat[..., 1], flat[..., 2]
  red = np.clip((r - np.maximum(g, b)) / 255.0, 0.0, 1.0)

  labels, count = ndimage.label((red > 0.12) & (alpha > 128))
  lamp = np.zeros((h, w), np.float32)
  lens = np.zeros((h, w), bool)
  if count:
    sizes = ndimage.sum(np.ones_like(labels), labels, range(1, count + 1))
    order = [1 + int(i) for i in np.argsort(sizes)[::-1]]
    sides = ndimage.binary_dilation(np.isin(labels, order[:2]), iterations=1)
    lit = np.clip((red - 0.10) / 0.35, 0.0, 1.0) * np.clip((r / 255.0 - 0.25) / 0.5, 0.0, 1.0)
    core = ndimage.gaussian_filter(np.where(sides, lit, 0.0), 0.6)
    lens = sides
    top = np.nonzero(sides.any(axis=1))[0].min()
    for label in order[2:]:
      cy, cx = ndimage.center_of_mass(labels == label)
      if w * 0.3 < cx < w * 0.7 and cy < top and sizes[label - 1] >= 12:
        stop = ndimage.binary_dilation(labels == label, iterations=1)
        core = np.maximum(core, ndimage.gaussian_filter(stop.astype(np.float32), 0.6))
        lens = lens | stop
        break
    radius, strength = LAMP_BLOOM
    bloom = ndimage.gaussian_filter(core, radius)
    lamp = np.maximum(core, np.clip(bloom / max(bloom.max(), 1e-6), 0.0, 1.0) * strength)

  # the light: the roof keeps it, the rear face is shaded from under the spoiler down to the bumper
  roof = roof_rows(pixels)
  y = np.arange(h, dtype=np.float32)
  face = FACE_LIGHT[0] + (FACE_LIGHT[1] - FACE_LIGHT[0]) * np.clip((y - roof) / max(1, h - roof), 0.0, 1.0)
  edge = np.clip((y - (roof - 6)) / 12.0, 0.0, 1.0)  # a soft turn from the roof to the face
  light = ROOF_LIGHT * (1.0 - edge) + face * edge
  shade = ((1.0 - light) / (1.0 - FACE_LIGHT[1]))[:, None, None]
  lit_rgb = flat * light[:, None, None] * (1.0 + (SHADE_TINT - 1.0) * shade)
  # the lamps' lenses turned off: the scene lights them
  off = ndimage.gaussian_filter(ndimage.binary_dilation(lens, iterations=1).astype(np.float32), 0.8)[..., None]
  lit_rgb = lit_rgb * (1.0 - off) + lit_rgb * LENS_OFF * off

  body = Image.fromarray(np.dstack([np.clip(lit_rgb, 0, 255), alpha]).astype(np.uint8), "RGBA")
  mask = np.clip(lamp * 255.0, 0, 255).astype(np.uint8)
  white = np.full(mask.shape + (3,), 255, np.uint8)
  return body, Image.fromarray(np.dstack([white, mask]), "RGBA")


def main() -> None:
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  ap.add_argument("picture")
  ap.add_argument("--width-m", type=float, default=2.2, help="the car's width in the picture, mirrors included")
  ap.add_argument("--anchor-up", type=float, default=0.0, help="output pixels from the car's bottom to the anchor")
  ap.add_argument("--key-tolerance", type=float, default=18.0)
  ap.add_argument("--raw", action="store_true", help="keep the picture's own look and draw no lamp mask")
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
  lamp_path = os.path.join(args.out, "ego_traverse_lamp.png")
  if args.raw:
    if os.path.exists(lamp_path):
      os.remove(lamp_path)
  else:
    car, lamp = hud_style(car)
    lamp.save(lamp_path, optimize=True)
  size = car.size
  car.save(os.path.join(args.out, "ego_traverse.png"), optimize=True)
  ax, ay = size[0] * 0.5, size[1] - args.anchor_up
  with open(os.path.join(args.out, "meta_ego.txt"), "w", encoding="utf-8") as f:
    f.write("# width height anchorX anchorY pxPerMetre  (the ego: a white 2023 Traverse Redline from behind)\n")
    f.write(f"{size[0]} {size[1]} {ax:.1f} {ay:.1f} {PPM:.1f}\n")
  print(f"ego_traverse.png {size[0]}x{size[1]}, anchor ({ax:.1f}, {ay:.1f}), {PPM:.0f} px/m")


if __name__ == "__main__":
  main()
