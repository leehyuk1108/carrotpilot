"""Optional, locally installed Korean road tiles. Same PMTiles v3 format as the hosted map."""
import os
import stat
import zlib
from pathlib import Path

from openpilot.selfdrive.navigation.pmtiles import PMTiles

KOREA_ROADS = Path('/data/navigation/kr-roads.pmtiles')


class LocalTiles:
  def __init__(self, path):
    self.fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
      st = os.fstat(self.fd)
      if not stat.S_ISREG(st.st_mode):
        raise ValueError('Expected regular PMTiles file')
      self.size = st.st_size
    except Exception:
      self.close()
      raise

  def read(self, offset, length):
    return os.pread(self.fd, length, offset)

  def prefetch(self, ranges):
    pass

  def close(self):
    if self.fd is not None:
      os.close(self.fd)
      self.fd = None


def local_roads(lat, lon, path=KOREA_ROADS):
  if 32 <= lat <= 39 and 124 <= lon <= 132:
    try:
      return PMTiles(LocalTiles(path))
    except (OSError, ValueError, EOFError, zlib.error):
      pass
  return None
