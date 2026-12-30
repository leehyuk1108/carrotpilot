"""Parked with the ignition on: in P, stopped and not engaged for PARKED_HOLD_S. The manager decides it at 2 Hz.

A comma that powers off with the ignition is never offroad, so jobs that waited for offroad (downloading and compiling
a driving model, ...) never ran on it. Those jobs may also run while parked.

The manager keeps the decision in memory for its own run conditions (offroad_or_parked) and rewrites a small state file
in shared memory every loop. Other processes read that file and stop as soon as it says no or stops being fresh, so a
failed write or a stalled manager can never leave a stale "parked". Leaving P, rolling, engaging, or carState going stale
ends parked at once; a gap in the manager's own loop starts the hold over.

Jobs may run when the car is off (not started and no ignition) or parked. With the ignition on but not started (booting,
too hot) they do not run.

Compile now: when the driving model's compile waits for memory in P, Carrot Web may ask for it anyway
(request_compile_now). While the car stays parked the manager then stops everything that frees real memory or the GPU
(COMPILE_NOW_STOPS): the models, the cameras, recording, the external cluster and the phone links. Leaving P cancels
the request and starts them again; so does the compile ending (the job clears the request).

Making a Jetson SSD (tools/jetlink/jetson_disk.py) asks for the same with the ignition on. Its request names the job and
lasts only while the job renews it, so nothing stays stopped after a job that died. It starts to write once the state
file says "room": everything in COMPILE_NOW_STOPS has really exited.

The request file belongs to one job from its creation to its removal: another job cannot replace it, and a renewal only
touches the time of the file, so it can never bring back a request that the manager removed.

Still running: what keeps the car's own messages going (pandad, card, controlsd, selfdrived: without them the GM ECM
faults cruise and LKAS within a second), hardwared, the screen and Carrot Web that show the progress, and the internet.
Also the small daemons, 10-20 MB each because they share the manager's memory: started again during a drive they could
not be forked from it (process.py) and would take more than that for the rest of the drive. And navdy_bridge, about
30 MB: the ambient-light module it drives can refuse to connect again for hours.

Nothing may control the car from the stop until the restarted driving model has a fresh history: the last outputs
would otherwise drive AlwaysLateral, or an engagement, with a stale path. Before stopping the models the manager sets
InternalModelSwitching (BLOCK_PARAM), the live model switch's block: selfdrived refuses to engage, controlsd keeps
AlwaysLateral off and nothing actuates while it is set. The manager never clears it: the restarted modeld finds it set
and clears it once its own outputs filled the history (modeld.LiveSwitch), and it is cleared at the next ignition. Not
with an eGPU, whose reload at the restart can take the car's control messages away (selfdriveInitializing). The models
come back during the drive, so they start without forking the manager (restart_spawns).
"""
import json
import os
import time

from openpilot.cereal import car, log

GearShifter = car.CarState.GearShifter

PARKED_HOLD_S = 5.0     # passing through P (a three-point turn) must not start a compile
MAX_LOOP_GAP_S = 1.5    # the manager loop runs at 2 Hz; a longer gap means nothing was watched meanwhile
MAX_CARSTATE_LAG_NS = int(0.3e9)
STALE_S = 2.0           # a state file older than this is not trusted by a running job
WEB_STALE_S = 0.8       # nor by Carrot Web before it writes a setting (the manager rewrites it every 0.5 s)
STATE_NAME = "carrot_parked.json"
COMPILE_NOW_NAME = "carrot_compile_now.json"
COMPILE_NOW_MAX_S = 45 * 60
COMPILE, JETSON_DISK = "compile", "jetson-disk"   # the jobs that may ask for it
JOB_STALE_S = 20.0      # a job that renews its request is gone when it has not done so for this long
COMPILE_NOW_STOPS = (
  "modeld", "dmonitoringmodeld", "signalcolord",
  "camerad", "encoderd", "stream_encoderd", "carrot_vision_encoderd", "carrot_webrtcd", "loggerd",
  "wayon_camerad", "wayon_encoderd", "wayon_cloud", "wayon_impactd", "wayon_live", "wayon_relay",
  "carrot_cluster", "carrot_man", "xiaoge_data", "jetson_image", "jetson_models",
)
BLOCK_PARAM = "InternalModelSwitching"
EGPU_PARAMS = ("UsbGpuPresent", "UsbGpuActive", "UsbGpuLoading")  # modeld: an eGPU is attached, drives or loads


def egpu_in_use(params) -> bool:
  """No compile now with an eGPU: modeld reloads it at the restart (selfdrived's selfdriveInitializing)."""
  return any(params.get_bool(key) for key in EGPU_PARAMS)

_allowed = False        # the manager's own latest decision (offroad_or_parked runs inside the manager)
_drive: float | None = None   # when the ignition last came on: one drive, for jobs that wait for the next one
_stop: tuple[str, float] | None = None  # the car is off or parked, and since when
_compile_now_drive: float | None = None  # the drive in which compile now last stopped COMPILE_NOW_STOPS


def _shm(name: str) -> str:
  # Paths.shm_path() without importing the hardware layer into Carrot Web: /dev/shm on the comma, /tmp on a Mac
  return os.path.join("/dev/shm" if os.path.isdir("/dev/shm") else "/tmp", name)


def state_path() -> str:
  return _shm(STATE_NAME)


def compile_now_path() -> str:
  return _shm(COMPILE_NOW_NAME)


def _write_json(path: str, data: dict) -> bool:
  try:
    tmp = f"{path}.{os.getpid()}.tmp"
    with open(tmp, "w") as f:
      json.dump(data, f)
    os.replace(tmp, path)
    return True
  except OSError:
    return False


def _create_request(path: str, data: dict, owner: str) -> bool:
  """Only when there is none. The file goes to whoever owns the state file: in a sticky folder the manager could not
  remove one of root's."""
  tmp = f"{path}.{os.getpid()}.tmp"
  try:
    with open(tmp, "w") as f:
      json.dump(data, f)
    os.chown(tmp, os.stat(owner).st_uid, -1)
    os.utime(tmp, (data["t"], data["t"]))
    os.link(tmp, path)
    return True
  except OSError:
    return False
  finally:
    clear_compile_now(tmp)


def _asked_at(req: dict, path: str) -> float:
  """When the request was made or last renewed, on the clock of time.monotonic(). Its file carries that as its time."""
  try:
    renewed = os.stat(path).st_mtime
  except OSError:
    return float("-inf")   # just removed
  return max(float(req["t"]), renewed) if renewed <= time.monotonic() + 1 else float(req["t"])


def _read_json(path: str) -> dict | None:
  try:
    with open(path) as f:
      data = json.load(f)
    return data if isinstance(data, dict) else None
  except (OSError, ValueError):
    return None


def parked_now(started: bool, sm) -> bool:
  """This instant: ignition on, carState and selfdriveState current, in P at a standstill and not moving, openpilot not
  engaged and nothing actuating. Unknown counts as not parked."""
  if not started or not (sm.alive['carState'] and sm.valid['carState'] and sm.alive['selfdriveState']):
    return False
  # the carState the manager holds must be about as new as the deviceState that woke it (same clock)
  if abs(sm.logMonoTime['deviceState'] - sm.logMonoTime['carState']) > MAX_CARSTATE_LAG_NS:
    return False
  cs, ss = sm['carState'], sm['selfdriveState']
  cc_active = sm.alive['carControl'] and (sm['carControl'].enabled or sm['carControl'].latActive or sm['carControl'].longActive)
  # vEgoRaw too: GM standstill is the rear wheels only (8 counts on all four wheels reads about 0.07 m/s)
  return (cs.gearShifter == GearShifter.park and cs.standstill and abs(cs.vEgoRaw) < 0.05 and
          not (ss.enabled or ss.active or cc_active))


class ParkedGate:
  def __init__(self, hold_s: float = PARKED_HOLD_S, max_gap_s: float = MAX_LOOP_GAP_S):
    self.hold_s = hold_s
    self.max_gap_s = max_gap_s
    self.since: float | None = None
    self.last: float | None = None
    self.parked = False

  def update(self, started: bool, sm, now: float) -> bool:
    gap = self.last is not None and now - self.last > self.max_gap_s
    self.last = now
    if not parked_now(started, sm):
      self.since = None
    elif gap or self.since is None:
      self.since = now  # a stall in the manager loop: nothing was watched, so the hold starts over
    self.parked = self.since is not None and now - self.since >= self.hold_s
    return self.parked


def track_drive(started: bool, ignition: bool, now: float) -> float | None:
  """Manager: one id per ignition cycle (when the ignition came on), None with the car off."""
  global _drive
  if not (started or ignition):
    _drive = None
  elif _drive is None:
    _drive = now
  return _drive


def track_stop(off: bool, parked: bool, now: float) -> float | None:
  """Manager: since when the car is off, or parked with the ignition on, without a break. P, D and P again is another stop."""
  global _stop
  place = "parked" if parked else "off" if off else None
  if place is None:
    _stop = None
  elif _stop is None or _stop[0] != place:
    _stop = place, now
  return _stop[1] if _stop else None


def restart_spawns() -> bool:
  """process_config spawn for COMPILE_NOW_STOPS: once compile now stopped them in this drive they start again during
  the drive, and forking the manager mid-drive can hang it in the kernel (the spawn=True note in process.py)."""
  return _compile_now_drive is not None and _compile_now_drive == _drive


class CompileNow:
  """Manager: a compile-now request from Carrot Web holds while the car stays parked in the same drive, without an
  eGPU."""
  def __init__(self):
    self.active = False
    self.job: str | None = None

  def update(self, parked: bool, drive: float | None, now: float, path: str | None = None, egpu: bool = False) -> bool:
    global _compile_now_drive
    path = path or compile_now_path()
    req = _read_json(path)
    if req is None:
      self.active, self.job = False, None
      return False
    job = req.get("job", COMPILE)
    try:
      # a request written after this loop took its time reads slightly in the future
      ok = (parked and not egpu and drive is not None and req.get("drive") == drive and job in (COMPILE, JETSON_DISK) and
            -1.0 <= now - _asked_at(req, path) <= (COMPILE_NOW_MAX_S if job == COMPILE else JOB_STALE_S))
    except (KeyError, TypeError, ValueError):
      ok = False
    if not ok:
      clear_compile_now(path)   # one shot: leaving P (or a new drive) ends it
    self.active, self.job = bool(ok), job if ok else None
    if self.active:
      _compile_now_drive = drive
    return self.active


def ignition_heard(sm) -> bool:
  """A panda says now whether the ignition is on. Without one it reads as off, which is right for jobs on a comma on a desk, but
  no reason to put a Jetson to sleep."""
  fresh = all(sm.alive[name] and sm.valid[name] for name in ('pandaStates', 'deviceState'))  # Not valid: a panda did not answer.
  return bool(fresh and any(ps.pandaType != log.PandaState.PandaType.unknown for ps in sm['pandaStates']))


def publish(started: bool, ignition: bool, parked: bool, known: bool = True, path: str | None = None,
            now: float | None = None, compile_now: bool = False, job: str | None = None, room: bool = False,
            heard: bool = False) -> None:
  """Manager, every loop: remember the decision and rewrite the state file (tmpfs, no flash wear). known: deviceState
  has arrived; before that the car is not taken to be off. With the ignition on but not started (booting, too hot)
  nothing runs. heard: ignition_heard()."""
  global _allowed
  now = time.monotonic() if now is None else now
  drive = track_drive(started, ignition, now)
  on = bool(started or ignition)
  _allowed = bool(known and (parked or not on))
  data = {"t": now, "started": bool(started), "ignition": bool(ignition), "ignition_heard": bool(heard), "parked": bool(parked), "allowed": _allowed,
          "since": track_stop(known and not on, parked, now),
          "after_compile_now": restart_spawns(),
          "drive": drive, "compile_now": bool(compile_now and parked), "job": (job or COMPILE) if compile_now and parked else None,
          "room": bool(room and compile_now and parked)}
  _write_json(path or state_path(), data)   # on failure readers see the old file go stale and stop


def offroad_or_parked(started: bool, params, CP) -> bool:
  """Manager run condition for offroad-only jobs that are also safe to run parked with the ignition on."""
  return _allowed


def read_state(path: str | None = None, now: float | None = None, max_age: float = STALE_S) -> dict | None:
  """The manager's latest decision, or None when missing, unreadable or older than max_age."""
  data = _read_json(path or state_path())
  try:
    age = (time.monotonic() if now is None else now) - float(data["t"])
  except (KeyError, TypeError, ValueError):
    return None
  return data if 0.0 <= age <= max_age else None


def job_allowed(state: dict | None = None, path: str | None = None) -> bool:
  """For a running job to check itself: the car off, or parked with the ignition on, said by a fresh state file."""
  state = read_state(path) if state is None else state
  return bool(state and state.get("allowed"))


def parked_fresh(path: str | None = None) -> bool:
  """For Carrot Web: parked with the ignition on right now, said by a fresh state file."""
  state = read_state(path, max_age=WEB_STALE_S)
  return bool(state and state.get("parked") and state.get("allowed"))


def web_allowed(explicitly_offroad: bool, path: str | None = None) -> bool:
  """For Carrot Web, before it changes something: the car off or parked, as the manager said in the last 0.8 s.
  Without that (an older manager, or a stalled one) only an explicit IsOnroad False counts, as before."""
  state = read_state(path, max_age=WEB_STALE_S)
  if state is not None:
    return bool(state.get("allowed"))
  return bool(explicitly_offroad)


def state_after(t0: float, path: str | None = None) -> dict | None:
  """Carrot Web, right before a write that matters while driving: the manager's state if it was written after t0
  (time.monotonic, shared by every process), else None. 'missing' when there is no state file at all (no manager)."""
  path = path or state_path()
  if not os.path.exists(path):
    return {"missing": True}
  state = _read_json(path)
  try:
    return state if state is not None and float(state["t"]) > t0 else None
  except (KeyError, TypeError, ValueError):
    return None


def asked_by(path: str | None = None) -> str | None:
  """The job that has a request right now, also when the manager has not stopped anything for it yet."""
  req = _read_json(path or compile_now_path())
  return req.get("job", COMPILE) if req else None


def stopped_for(state: dict | None) -> str | None:
  """The job the manager has stopped COMPILE_NOW_STOPS for, or None."""
  return (state.get("job") or COMPILE) if state and state.get("compile_now") else None


def request_compile_now(path: str | None = None, state_file: str | None = None, job: str = COMPILE) -> bool:
  """Ask the manager to make room for the job while the car stays parked in this drive. Not while another one has it, or
  has asked for it."""
  state = read_state(state_file, max_age=WEB_STALE_S)
  if not (state and state.get("parked") and state.get("allowed") and state.get("drive") is not None) or stopped_for(state) not in (None, job):
    return False
  path = path or compile_now_path()
  data = {"drive": state["drive"], "t": time.monotonic(), "job": job}
  if _create_request(path, data, state_file or state_path()):
    return True
  return (_read_json(path) or {}).get("drive") == state["drive"] and renew_request(job, path)


def renew_request(job: str, path: str | None = None) -> bool:
  """The job is still there. False once the manager ended its request (it left P, or another drive)."""
  path = path or compile_now_path()
  if (_read_json(path) or {}).get("job") != job:
    return False
  try:
    now = time.monotonic()
    os.utime(path, (now, now))
    return True
  except OSError:
    return False


def end_request(job: str, path: str | None = None) -> None:
  """The job is over: the manager starts everything again. Leaves the request of another job alone."""
  if (_read_json(path or compile_now_path()) or {}).get("job") == job:
    clear_compile_now(path)


def clear_compile_now(path: str | None = None) -> None:
  try:
    os.unlink(path or compile_now_path())
  except OSError:
    pass


def ignition_on(state: dict | None) -> bool:
  """Whether the driving processes may be up (resource limits apply). Unknown counts as on."""
  return state is None or bool(state.get("ignition") or state.get("started"))
