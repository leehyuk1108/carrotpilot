#!/usr/bin/env python3
"""Make assets/images/fuelpump_circle_pump.png: the pump inside SF Symbol fuelpump.circle, without its ring.

Layout 3 draws the ring itself (a dim track and a progress arc, as the Navdy HUD's fuel gauge) and lays this pump
over it. On a Mac with SF Symbols:

  swiftc -O tools/export_sf_symbol.swift -o /tmp/export_sf_symbol
  /tmp/export_sf_symbol fuelpump.circle 256 /tmp/fuelpump_circle_256.png
  python3 tools/split_fuelpump_circle.py /tmp/fuelpump_circle_256.png assets/images/fuelpump_circle_pump.png

The output is square and spans the ring's outside diameter, so drawing it into the ring's bounding square puts the
pump where the symbol has it. It prints the ring's measured inner/outer radius ratio (cluster_layout3.FUEL_RING_W).
"""
import sys

import numpy as np
from PIL import Image

OUT_PX = 80   # twice the HUD's ring diameter, for a clean bilinear downscale


def main(src: str, dst: str) -> None:
  rgba = np.array(Image.open(src).convert("RGBA"))
  alpha = rgba[:, :, 3].astype(float)
  ys, xs = np.nonzero(alpha > 8)
  cx, cy = (xs.min() + xs.max() + 1) * 0.5, (ys.min() + ys.max() + 1) * 0.5
  yy, xx = np.mgrid[0:alpha.shape[0], 0:alpha.shape[1]]
  r = np.hypot(xx + 0.5 - cx, yy + 0.5 - cy)
  profile = [(radius, alpha[(r >= radius - 0.5) & (r < radius + 0.5)].mean()) for radius in range(int(r.max()))]
  outer = max(radius for radius, mean in profile if mean >= 128)
  inner = min(radius for radius, mean in profile if mean >= 128 and radius > outer * 0.6)
  outer, inner = outer + 0.5, inner - 0.5
  pump = rgba.copy()
  pump[:, :, 3] = np.where(r < (inner - 3.0), pump[:, :, 3], 0)
  box = (round(cx - outer), round(cy - outer), round(cx + outer), round(cy + outer))
  Image.fromarray(pump).crop(box).resize((OUT_PX, OUT_PX), Image.Resampling.LANCZOS).save(dst)
  print(f"centre ({cx:.1f}, {cy:.1f}) outer {outer:.1f} inner {inner:.1f} ring width / outer radius {(outer - inner) / outer:.3f}")


if __name__ == "__main__":
  main(sys.argv[1], sys.argv[2])
