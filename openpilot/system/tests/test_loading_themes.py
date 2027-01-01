import itertools
import json
import shutil

import pytest

from openpilot.system.ui.loading import options as cfg


def test_existing_selection_and_profiles(tmp_path):
  profile = tmp_path / "config"
  assert cfg.read_profile(profile) == cfg.Options()
  assert cfg.STOCK.is_file()
  assert cfg.theme_for("white").name == "HLPilot K8"
  assert cfg.theme_for("white").style == "lights"
  for args in itertools.product(("white", "stock"), (True, False), ("slow", "normal", "fast"), (0, 3, 5, 10), (True, False)):
    opt = cfg.Options(*args)
    cfg.write_text(profile, opt.encode())
    assert cfg.read_profile(profile) == opt
  for bad in ["", "white 1 slow 30 0\n", "white 1 slow 0 2\n", "white 1 fast 3 1\nx", "../white 1 slow 0 0\n"]:
    cfg.write_text(profile, bad)
    assert cfg.read_profile(profile) == cfg.Options()


def test_drop_in_theme_and_recovery(tmp_path, monkeypatch):
  profile = tmp_path / "config"
  entry = tmp_path / "new_design"
  entry.mkdir()
  spec = entry / "theme.json"
  spec.write_text(json.dumps({"name": "새 디자인", "style": "fade"}))
  bg = entry / "boot.png"
  shutil.copyfile(cfg.theme_for("white").background, bg)
  opt = cfg.Options("new_design")
  cfg.write_text(profile, opt.encode())
  monkeypatch.setattr(cfg, "THEMES", tmp_path)
  assert [t.id for t in cfg.themes()] == ["stock", "new_design"]
  assert cfg.theme_for(opt.design).preview == bg
  assert cfg.read_profile(profile) == opt
  for key in ["../new_design", "/new_design", ".", "stock/..", "New Design", 1, None]:
    assert cfg.theme_for(key) is None
  good = bg.read_bytes()
  for corrupt in (good[:29], good[:60] + b"x" + good[61:], bytes(512 * 1024 + 1)):
    bg.write_bytes(corrupt)
    assert cfg.read_profile(profile) == cfg.Options()
    assert [t.id for t in cfg.themes()] == ["stock"]
  bg.write_bytes(good)
  for raw in ["{", "[]", '{"name":"x","style":"lights"}', '{"name":"x","style":"unknown"}', '{"name":"x","style":"fade","run":"x"}']:
    spec.write_text(raw)
    assert cfg.theme_for(opt.design) is None
  assert profile.read_text() == opt.encode()


def test_genesis_sequence_theme_and_recovery(tmp_path, monkeypatch):
  theme = cfg.theme_for("genesis")
  assert theme is not None and theme.name == "GENESIS" and theme.style == "sequence"
  assert theme.preview.name == "sequence.png"
  profile = tmp_path / "config"
  for args in itertools.product(("genesis",), (True, False), ("slow", "normal", "fast"), (0, 3, 5, 10), (True, False)):
    opt = cfg.Options(*args)
    cfg.write_text(profile, opt.encode())
    assert cfg.read_profile(profile) == opt
  themes_copy = tmp_path / "themes"
  shutil.copytree(cfg.THEMES, themes_copy)
  monkeypatch.setattr(cfg, "THEMES", themes_copy)
  seq = themes_copy / "genesis" / "sequence.png"
  good = seq.read_bytes()
  for corrupt in (good[:24], good[:64] + bytes([good[64] ^ 1]) + good[65:]):
    seq.write_bytes(corrupt)
    assert cfg.theme_for("genesis") is None
    assert cfg.read_profile(profile) == cfg.Options()


def test_atomic_save_failure(tmp_path, monkeypatch):
  def fail(*args):
    raise OSError

  profile = tmp_path / "config"
  cfg.write_text(profile, cfg.Options().encode())
  monkeypatch.setattr(cfg.os, "replace", fail)
  with pytest.raises(OSError):
    cfg.write_text(profile, cfg.Options("white").encode())
  assert profile.read_text() == cfg.Options().encode()
  assert list(tmp_path.iterdir()) == [profile]
