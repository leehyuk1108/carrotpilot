"""Keep these tests away from the real car.

On a comma whose OBD dongle is connected, a request written to the real /dev/shm/obd-body moves the car. On 2026-12-23
test_b1_remote did just that, with the owner next to the car: the windows moved and the horn sounded. Every test here
gets its own copies of the files b1_remote, b1_alerts and obd_control talk through.
"""
import sys

import pytest

CARROT = "openpilot.selfdrive.carrot."
REAL = ("/dev/shm/", "/data/")


@pytest.fixture(autouse=True)
def away_from_the_car(tmp_path_factory, monkeypatch):
  home = tmp_path_factory.mktemp("not-the-car")

  def aside(v):
    return str(home / v.strip("/").replace("/", "_")) if isinstance(v, str) and v.startswith(REAL) else v
  for name in ("b1_remote", "b1_alerts", "obd_control"):
    module = sys.modules.get(CARROT + name)
    if module is None:
      continue   # not imported by the tests being run
    for k, v in list(vars(module).items()):
      if k.isupper() and aside(v) is not v:
        monkeypatch.setattr(module, k, aside(v))
    # paths given as default arguments were bound when the module was loaded
    made = [f for f in vars(module).values() if getattr(f, "__module__", None) == module.__name__]
    for f in made + [c.__init__ for c in made if isinstance(c, type)]:
      given = getattr(f, "__defaults__", None)
      if given and any(aside(v) is not v for v in given):
        monkeypatch.setattr(f, "__defaults__", tuple(map(aside, given)))
