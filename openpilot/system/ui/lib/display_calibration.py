import os
import re
import subprocess
from contextlib import contextmanager
from importlib.metadata import PackageNotFoundError, version


def _magic_failed() -> bool:
  """Whether the current magic said that the display did not take the calibration.

  Without a word from it the display is calibrated: magic of AGNOS 20.8 does it at every start, from the same files as our
  shader. Its line cannot be required. The journal is small and in memory, so it is gone when the UI starts again an hour
  later, and at a busy start the question may take too long. The display cannot be asked either: the kernel answers 0 for
  the color properties whatever they are."""
  try:
    invocation = subprocess.check_output(
      ["systemctl", "show", "magic.service", "--property=InvocationID", "--value"],
      stderr=subprocess.DEVNULL, timeout=0.4,
    ).strip()
    if not re.fullmatch(rb"[0-9a-f]{32}", invocation):
      return False

    result = subprocess.check_output(
      ["journalctl", "-b", "--quiet", "--no-pager", "-o", "cat", "-n", "1",
       "--grep=Failed to set SDE_DSPP|Successfully setup color correction", f"_SYSTEMD_INVOCATION_ID={invocation.decode('ascii')}"],
      stderr=subprocess.DEVNULL, timeout=0.4,
    )
  except (OSError, subprocess.SubprocessError):
    return False
  return b"Failed to set" in result


def _use_system_calibration(hardware) -> bool:
  if "DISABLE_COLOR_CORRECTION" in os.environ or "COLOR_CORRECTION_PATH" in os.environ:
    return False
  try:
    return (hardware.get_device_type() in ("tizi", "c3x") and hardware.get_os_version() == "20.8-carrot-bt1"
            and version("comma-deps-raylib") == "6.0.0.1.post103" and not _magic_failed())
  except (OSError, PackageNotFoundError):
    return False


@contextmanager
def display_calibration(hardware):
  # AGNOS 20.8 magic applies the C3X panel calibration in hardware. Our
  # EGL-compatible raylib reads the same gains into a shader at InitWindow.
  if not _use_system_calibration(hardware):
    yield False
    return

  os.environ["DISABLE_COLOR_CORRECTION"] = "1"
  try:
    yield True
  finally:
    os.environ.pop("DISABLE_COLOR_CORRECTION", None)
