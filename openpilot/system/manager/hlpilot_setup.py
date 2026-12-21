"""Fresh-install setup gate.

A freshly installed HLPilot must not go onroad before its owner has gone
through the essential settings on Carrot Web (car, long control, lane change,
legal notice). Until then the device shows a QR code to Carrot Web
(selfdrive/ui/widgets/hlpilot_setup.py) and hardwared keeps it offroad.

The decision is made once, by manager_init, BEFORE it writes the default of
every unset param: CarSelected3 has a default, so after any earlier boot of a
carrot build it is on disk. Still unset therefore means this /data/params has
never run one. Together with "no car ever fingerprinted" and "no Carrot Web
intro on record" that is a first install. Devices that update from an earlier
build are never gated.

The flag is cleared by the intro's completion (carrot/server/features/intro/
state.py mark_completed) or by the hidden long press on the device screen.
Anything that fails here leaves the device ungated: a gate that cannot be
opened is worse than none.
"""
import os

SETUP_REQUIRED_PARAM = "HLPilotSetupRequired"
FIRST_BOOT_PROBE = "CarSelected3"   # carrot param with a default: on disk after any earlier boot
INTRO_STATE_FILE = "intro.json"     # carrot/server/features/intro/state.py


def carrot_state_dir() -> str:
  # Same place as carrot/server/config.py CARROT_STATE_DIR, without importing the web server.
  return os.path.join(os.environ.get("CARROT_DATA_DIR", "/data/carrot"), "state")


def _text(value) -> str:
  if isinstance(value, (bytes, bytearray)):
    value = bytes(value).decode("utf-8", errors="replace")
  return str(value if value is not None else "").strip()


def used_before(params, state_dir: str) -> str:
  """Why this device is not a first install, or "" when it is."""
  if params.get(FIRST_BOOT_PROBE) is not None:
    return "booted_before"
  if _text(params.get("CarName")):
    return "car_fingerprinted"
  if os.path.isfile(os.path.join(state_dir, INTRO_STATE_FILE)):
    return "intro_on_record"
  return ""


def decide_setup_gate(params, state_dir: str | None = None) -> bool | None:
  """Gate a first install. Runs at most once per device: returns None when the
  flag was already decided, else the value it wrote. Call before the param
  defaults are written."""
  if params.get(SETUP_REQUIRED_PARAM) is not None:
    return None
  required = not used_before(params, state_dir or carrot_state_dir())
  params.put_bool(SETUP_REQUIRED_PARAM, required)
  return required


def setup_required(params) -> bool:
  try:
    return bool(params.get_bool(SETUP_REQUIRED_PARAM))
  except Exception:
    return False
