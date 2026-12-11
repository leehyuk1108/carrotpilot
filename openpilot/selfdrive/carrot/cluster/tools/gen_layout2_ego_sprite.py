#!/usr/bin/env python3
"""Make HUD layout 2/3's ego sprite (the user's white 2023 Traverse Redline seen from behind) from a rendered or
generated picture of the car on a transparent background.

The picture is cut to the car, scaled so its full width (mirror to mirror) is --width-m metres at PPM px per metre,
and written to assets/layout2_vehicles/ego_traverse.png with meta_ego.txt (width height anchorX anchorY pxPerMetre).
The anchor is the bottom centre of the car (the tyres on the ground), which the scene puts on the ego's ground point;
--anchor-up moves it up by that many pixels of the output when the picture shows ground below the tyres.
A picture without transparency is keyed out from its corner colour (a plain studio background). Only the largest
opaque piece is kept, so a generator's corner mark or a stray speck does not widen the frame.

The picture is then drawn over in the cluster's own style, like the Navdy cars around it (--raw keeps it as it is):
- the roof is pressed to ROOF_SQUASH of its height: the scene draws every car with its length squashed (0.3), so
  from the ego's 28 degrees a roof shows as a thin strip, not as the wide one of a picture taken from higher up;
- small detail is smoothed away to the Navdy renders' softness at the size it is drawn (the outline stays sharp);
- the brightness is put on the Navdy ego's low contrast greys: a light grey body, mid grey glass, dark grey trim;
- the light falls from above, and the two tail lamps are cut out into ego_traverse_lamp.png, a white mask the scene
  tints with the same tail-light red as every other car. Other red bits (reflectors, the high stop lamp) stay a dim
  red in the body.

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


# brightness (0..1) -> HUD colour, the Navdy ego's greys: tyres, trim, glass, shaded body, lit body
TONE = ((0.00, (26, 29, 35)), (0.18, (56, 61, 70)), (0.35, (82, 89, 99)), (0.60, (140, 147, 157)),
        (0.85, (190, 196, 204)), (1.00, (212, 217, 224)))
TOP_LIGHT = 0.12     # the bottom row is this much darker than the roof, as if lit from above
ROOF_SQUASH = 0.5    # the roof's height kept (see the module notes)
DRAWN_PX_PER_M = 68  # about how big the scene draws the ego (520 / 6.1 px/m at scale 0.8)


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
  """(body, lamp mask): the scaled car redrawn in the cluster's style, and its two tail lamps as a white mask."""
  pixels = np.asarray(car)
  roof = roof_rows(pixels)
  if roof:
    top = Image.fromarray(pixels[:roof]).convert("RGBa").resize((car.width, max(1, round(roof * ROOF_SQUASH))),
                                                                Image.Resampling.LANCZOS).convert("RGBA")
    pixels = np.concatenate([np.asarray(top), pixels[roof:]])
  pixels = pixels.astype(np.float32)
  alpha = pixels[..., 3]
  h, w = alpha.shape
  # smooth away what is smaller than the drawn car shows: down to its drawn size, a median there, and back up
  small = (max(1, round(w * DRAWN_PX_PER_M / PPM)), max(1, round(h * DRAWN_PX_PER_M / PPM)))
  rgb = Image.fromarray(pixels[..., :3].astype(np.uint8)).resize(small, Image.Resampling.BOX)
  rgb = rgb.filter(ImageFilter.MedianFilter(3)).resize((w, h), Image.Resampling.BICUBIC)
  flat = np.asarray(rgb.filter(ImageFilter.GaussianBlur(0.5))).astype(np.float32)
  r, g, b = flat[..., 0], flat[..., 1], flat[..., 2]
  lum = (0.2126 * r + 0.7152 * g + 0.0722 * b) / 255.0
  red = np.clip((r - np.maximum(g, b)) / 255.0, 0.0, 1.0)

  labels, count = ndimage.label((red > 0.18) & (alpha > 128))
  lamp = np.zeros_like(lum)
  if count:
    sizes = ndimage.sum(np.ones_like(labels), labels, range(1, count + 1))
    lamps = ndimage.binary_dilation(np.isin(labels, 1 + np.argsort(sizes)[::-1][:2]), iterations=1)
    lit = np.clip((red - 0.10) / 0.35, 0.0, 1.0) * np.clip((r / 255.0 - 0.25) / 0.5, 0.0, 1.0)
    lamp = ndimage.gaussian_filter(np.where(lamps, lit, 0.0), 0.8)

  stops = np.array([t for t, _ in TONE])
  colours = np.array([c for _, c in TONE], np.float32)
  tone = np.stack([np.interp(lum, stops, colours[:, c]) for c in range(3)], axis=2)
  reddish = np.clip((red - 0.08) / 0.3, 0.0, 1.0)[..., None]
  tone = tone * (1.0 - reddish) + np.stack([r * 0.5, g * 0.25, b * 0.25], axis=2) * reddish
  tone *= 1.0 - TOP_LIGHT * np.linspace(0.0, 1.0, h)[:, None, None]

  body = Image.fromarray(np.dstack([np.clip(tone, 0, 255), alpha]).astype(np.uint8), "RGBA")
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
