"""Read-only theme discovery. This also runs before Params and UI dependencies are built."""

import json
import os
import re
import struct
import tempfile
import zlib
from pathlib import Path
from typing import NamedTuple

PROFILE = Path("/data/hlpilot/loading/v3/config")  # Keep existing device selections.
STILL = Path("/tmp/hl-loading-still")
THEMES = Path(__file__).resolve().parent / "themes"
STOCK = THEMES.parents[3] / "selfdrive/assets/hlpilot_boot_bg.png"
MODEL = Path("/sys/firmware/devicetree/base/model")


def supported():
  try:
    return MODEL.read_bytes().rstrip(b"\0\r\n").lower().removeprefix(b"comma ") in (b"mici", b"c4")
  except OSError:
    return False


class Theme(NamedTuple):
  id: str
  name: str
  style: str
  background: Path
  preview: Path


def _png(path: Path, width: int, height: int) -> bool:
  # Validate small, non-interlaced RGB(A) files without importing PIL at boot.
  if path.is_symlink() or not path.is_file() or path.stat().st_size > 512 * 1024:
    return False
  data = path.read_bytes()
  if not data.startswith(b"\x89PNG\r\n\x1a\n") or data[8:16] != b"\0\0\0\rIHDR":
    return False
  w, h, depth, mode, compression, filtering, interlace = struct.unpack(">IIBBBBB", data[16:29])
  if (w, h, depth, compression, filtering, interlace) != (width, height, 8, 0, 0, 0) or mode not in (2, 6):
    return False
  offset = 8
  pixels = bytearray()
  while offset + 12 <= len(data):
    size, tag = struct.unpack_from(">I4s", data, offset)
    end = offset + size + 8
    if end + 4 > len(data) or zlib.crc32(data[offset + 4 : end]) != int.from_bytes(data[end : end + 4], "big"):
      return False
    if tag == b"IDAT":
      pixels.extend(data[offset + 8 : end])
    elif tag == b"IEND":
      stride = 1 + width * (3 if mode == 2 else 4)
      decoder = zlib.decompressobj()
      raw = decoder.decompress(pixels, stride * height + 1)
      return decoder.eof and len(raw) == stride * height and all(v <= 4 for v in raw[::stride])
    offset = end + 4
  return False


def theme_for(key: str) -> Theme | None:
  if key == "stock":
    return Theme("stock", "기존 HLPilot", "stock", STOCK, STOCK)
  if not isinstance(key, str) or not re.fullmatch(r"[a-z][a-z0-9_-]{0,31}", key):
    return None
  directory = THEMES / key
  manifest = directory / "theme.json"
  try:
    if directory.is_symlink() or not directory.is_dir() or manifest.is_symlink() or not manifest.is_file() or manifest.stat().st_size > 1024:
      return None
    spec = json.loads(manifest.read_text(encoding="utf-8"))
    if not isinstance(spec, dict) or set(spec) != {"name", "style"}:
      return None
    name, style = spec["name"], spec["style"]
    if not isinstance(name, str) or not name.isprintable() or not name.strip() or len(name) > 40 or style not in ("lights", "fade", "sequence"):
      return None
    bg = directory / "boot.png"
    sheets = {"lights": ("light.png", 268, 420), "sequence": ("sequence.png", 448, 240)}
    preview = directory / sheets[style][0] if style in sheets else bg
    if not _png(bg, 536, 268) or (style in sheets and not _png(preview, *sheets[style][1:])):
      return None
    return Theme(key, name.strip(), style, bg, preview)
  except (OSError, ValueError, struct.error, zlib.error, RecursionError):
    return None


def themes():
  yield theme_for("stock")
  try:
    keys = sorted(d.name for d in THEMES.iterdir() if d.name != "stock")
  except OSError:
    return
  for key in keys:
    if theme := theme_for(key):
      yield theme


class Options(NamedTuple):
  design: str = "stock"
  welcome: bool = True
  speed: str = "normal"
  minimum: int = 0
  progress: bool = True

  @property
  def rate(self):
    return {"slow": 0.70, "normal": 1.0, "fast": 1.45}[self.speed]

  def encode(self):
    return f"{self.design} {int(self.welcome)} {self.speed} {self.minimum} {int(self.progress)}\n"

  @classmethod
  def checked(cls, data):
    if not isinstance(data, dict) or set(data) != set(cls._fields):
      raise ValueError("invalid loading profile")
    obj = cls(**data)
    if (
      theme_for(obj.design) is None
      or obj.speed not in ("slow", "normal", "fast")
      or type(obj.minimum) is not int
      or obj.minimum not in (0, 3, 5, 10)
      or type(obj.welcome) is not bool
      or type(obj.progress) is not bool
    ):
      raise ValueError("invalid loading option")
    return obj


def read_profile(path=PROFILE):
  try:
    if path.is_symlink() or not path.is_file() or path.stat().st_size > 96:
      return Options()
    line = path.read_text(encoding="ascii")
    theme, welcome, speed, duration, progress = line.split()
    opt = Options.checked({"design": theme, "welcome": welcome == "1", "speed": speed, "minimum": int(duration), "progress": progress == "1"})
    return opt if opt.encode() == line else Options()
  except (ValueError, OSError):
    return Options()


def write_text(path, text):
  path.parent.mkdir(parents=True, exist_ok=True)
  f = tempfile.NamedTemporaryFile(dir=path.parent, delete=False, mode="w", encoding="ascii", newline="\n")
  temp = Path(f.name)
  try:
    with f:
      f.write(text)
      f.flush()
      if path != STILL:
        os.fsync(f.fileno())
    os.replace(temp, path)
  finally:
    temp.unlink(missing_ok=True)


if __name__ == "__main__" and supported():
  selected = read_profile().design
  if selected != "stock" and (theme := theme_for(selected)):
    print(theme.background)
