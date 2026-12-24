import json
import os
from pathlib import Path
import stat
import tempfile
import unittest  # noqa: TID251
from unittest.mock import patch  # noqa: TID251

from openpilot.selfdrive.carrot.phone_doors import settings

PHONE = "AA:BB:CC:00:11:22"


class SettingsTest(unittest.TestCase):
  def setUp(self):
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.directory, self.runtime = Path(folder.name) / "door", Path(folder.name) / "runtime"

  def test_register_and_forget(self):
    self.assertIsNone(settings.registered(self.directory))
    settings.register(PHONE, self.directory)
    self.assertEqual(settings.registered(self.directory), PHONE)
    self.assertEqual(settings.profile(self.directory), ({"near": -15, "far": -20, "thresholdRevision": 0}, 0))
    self.assertEqual(stat.S_IMODE(self.directory.stat().st_mode), 0o700)
    for name in (settings.ADDRESS, settings.PROFILE):
      self.assertEqual(stat.S_IMODE((self.directory / name).stat().st_mode), 0o600)
    self.assertEqual(sorted(p.name for p in self.directory.iterdir()), [settings.ADDRESS, settings.PROFILE])
    settings.forget(self.directory)
    self.assertIsNone(settings.registered(self.directory))
    settings.forget(self.directory)   # again: nothing left to do
    with self.assertRaises(ValueError):
      settings.set_sensitivity(1, self.directory)

  def test_only_a_real_address_in_a_private_file_counts(self):
    for text in ("", "phone", "aa:bb:cc:00:11:22", "00:00:00:00:00:00", "02:00:00:00:00:00", PHONE + "\n" + PHONE):
      with self.assertRaises(ValueError):
        settings.register(text, self.directory)
      self.directory.mkdir(mode=0o700, exist_ok=True)
      (self.directory / settings.ADDRESS).write_text(text)
      (self.directory / settings.ADDRESS).chmod(0o600)
      self.assertIsNone(settings.registered(self.directory), text)
    (self.directory / settings.ADDRESS).write_text(PHONE)
    self.assertEqual(settings.registered(self.directory), PHONE)
    (self.directory / settings.ADDRESS).chmod(0o644)
    self.assertIsNone(settings.registered(self.directory))
    other = self.directory / "elsewhere"
    os.replace(self.directory / settings.ADDRESS, other)
    other.chmod(0o600)
    (self.directory / settings.ADDRESS).symlink_to(other)
    self.assertIsNone(settings.registered(self.directory))
    self.directory.chmod(0o755)
    with self.assertRaises(ValueError):
      settings.register(PHONE, self.directory)

  def test_sensitivity(self):
    settings.register(PHONE, self.directory)
    self.assertEqual(settings.sensitivity(self.directory), 2)
    for step, near in enumerate((-12, -14, -15, -16, -17)):
      settings.set_sensitivity(step, self.directory)
      data, revision = settings.profile(self.directory)
      self.assertEqual((data["near"], data["far"], revision, settings.sensitivity(self.directory)), (near, -20, step + 1, step))

  def test_a_profile_of_the_older_tool_is_kept(self):
    settings.register(PHONE, self.directory)
    path = self.directory / settings.PROFILE
    path.write_text(json.dumps({"near": -19, "far": -23, "scope": "words of its own", "thresholdRevision": 14}))
    self.assertEqual(settings.sensitivity(self.directory), 4)   # the nearest step
    settings.set_sensitivity(0, self.directory)
    self.assertEqual(settings.profile(self.directory),
                     ({"near": -12, "far": -20, "scope": "words of its own", "thresholdRevision": 15}, 15))
    path.write_text("broken")
    settings.register(PHONE, self.directory)
    self.assertEqual(settings.profile(self.directory)[0]["near"], -15)

  def test_live_only_while_fresh(self):
    self.assertIsNone(settings.live(self.runtime))
    with patch.object(settings.time, "monotonic_ns", return_value=1_000_000_000):
      for status in ("received", "not_seen", "park_required"):
        settings.publish(3, -25 if status == "received" else None, status, self.runtime)
        self.assertEqual(settings.live(self.runtime), status)
      self.assertEqual(json.loads((self.runtime / settings.LIVE).read_text()),
                       {"revision": 3, "rssi": None, "status": "park_required", "stamp": 1000})
    with patch.object(settings.time, "monotonic_ns", return_value=14_000_000_000):
      self.assertIsNone(settings.live(self.runtime))
    (self.runtime / settings.LIVE).write_text("[]")
    self.assertIsNone(settings.live(self.runtime))
