from contextlib import closing

from openpilot.selfdrive.navigation.local_roads import local_roads
from openpilot.selfdrive.navigation.tests.test_rendering import make_archive, road_tile


def test_only_use_installed_archive_inside_region(tmp_path):
  path = tmp_path / "kr.pmtiles"
  assert local_roads(37., 127., path) is None
  path.write_bytes(make_archive(leaf=True))
  assert local_roads(40., 125., path) is None
  assert local_roads(37., 133., path) is None
  with closing(local_roads(37., 127., path)) as src:
    src.prefetch([(0, 0, 0)])
    assert src.get(0, 0, 0) == road_tile()
    assert src.get(1, 0, 0) is None
  assert src.source.fd is None


def test_unusable_file_keeps_normal_provider(tmp_path):
  path = tmp_path / "bad.pmtiles"
  path.write_bytes(b"truncated")
  alias = tmp_path / "alias"
  alias.symlink_to(path)
  for candidate in (path, tmp_path, alias):
    assert local_roads(37., 127., candidate) is None
