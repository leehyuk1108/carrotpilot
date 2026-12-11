#!/usr/bin/env python3
"""Crop a white SF Symbol render (tools/export_sf_symbol.swift) to its ink and scale it to a given height.

  /tmp/export_sf_symbol thermometer.medium 256 /tmp/thermometer_medium_256.png
  python3 tools/crop_sf_symbol.py /tmp/thermometer_medium_256.png assets/images/thermometer_medium.png 56

The HUD draws it by height (layout 3's status row), so the PNG holds the glyph only, at about twice the drawn size.
"""
import sys

from PIL import Image


def main(src: str, dst: str, height: int) -> None:
  image = Image.open(src).convert("RGBA")
  left, top, right, bottom = image.getchannel("A").point(lambda a: 255 if a > 8 else 0).getbbox()
  glyph = image.crop((left - 1, top - 1, right + 1, bottom + 1))
  width = max(1, round(glyph.width * height / glyph.height))
  glyph.resize((width, height), Image.Resampling.LANCZOS).save(dst)
  print(f"{dst}: {width}x{height}")


if __name__ == "__main__":
  main(sys.argv[1], sys.argv[2], int(sys.argv[3]))
