"""Open the car's doors when its holder's phone comes near and lock them when it goes away.

The phone is bonded to the comma over Bluetooth (Settings -> Connected devices registers it). Only a link encrypted with
that bond is read, so another device under the same address opens nothing. How strong the link is says how near the phone
is, the phone app says whether it is being walked with (motion.py), and the Carrot-B1 board turns the locks. In a car
without the board the phone turns them, through Multipack (by_phone.py).

Nothing happens while the car is driven: only with the ignition off, or standing in P after somebody got out."""

import asyncio
from collections import deque
from contextlib import suppress
from datetime import datetime
import errno
import json
import math
import os
from pathlib import Path
import re
import socket
from statistics import median
import struct
import subprocess
import tempfile
import time

from openpilot.common import jetson_nap
from openpilot.common.swaglog import cloudlog

from . import by_phone, motion as phone_motion, settings as link_settings
from .doors import (
  PRIVATE_DIR, DoorCommand, IgnitionGuard, Result, diagnostic_waiting, one_request, private_directory, read_private_file,
  run_command, send_command, vehicle_check,
)
from .motion import MOVED, STEPPED, WALKED

LOCAL_LOCK_STATE = Path("/data/wayon_cloud/door_lock_status.json")
CAR_STATE = Path("/data/carrot-b1/car.json")     # b1_remote's: what the Carrot-B1 board hears on the low-speed CAN
HANDLE_STATE = Path("/dev/shm/b1-handle.json")   # written by b1_remote when an outside handle button is pressed
STANDING_STATE = Path("/dev/shm/carrot_parked.json")   # the manager's, every 0.5 s: ignition on, in P, at a standstill for 5 s
DOOR_SWITCH = Path("/dev/shm/params/d/OffroadDoorOpen")   # navdy_bridge's, also while the ignition is on
SECURITY = struct.pack("BB", 4, 0)
MAX_GAP = 6.0
CONFIRM_S = 3.0
DEPARTURE_CONFIRM_S = 5.0
DEPARTURE_WINDOW_S = 45.0
ABSENCE_CONFIRM_S = 18.0
ABSENCE_MAX_GAP = 9.0
RETURN_CONFIRM_WINDOW_S = 15.0
RETURN_MAX_MISSES = 2
LOCAL_LOCK_EDGE_MAX_AGE_S = 12
AUTO_LOCK_EDGE_WINDOW_S = 8
UNLOCK_TRACE_WINDOW_S = 75
UNLOCK_TRACE_MAX_SAMPLES = 400
# Near the car the controller refreshes link RSSI every ~0.13 s, so poll faster while an unlock is possible.
FAST_ZONE_MARGIN_DB = 10
FAST_HOLD_S = 3.0
FAST_PERIOD_S = .2
FULL_SAMPLE_INTERVAL_S = 1.0
RECEIVED_PERIOD_S = 1.25
# The car waking for a remote command can trip the park guard for a moment; keep the arrival through that.
PARK_BLIP_S = 20
# With the ignition on the phone is looked for only while the car stands in P and a door was opened since it stopped.
STANDING_FRESH_S = 1.5
STANDING_POLL_S = .5
# Without the board the phone itself locks the car, see by_phone. It may need minutes, or do it when nobody can tell it.
LOCK_BY_PHONE_S = 330.0
GOT_OUT_S = 10.0   # how long after the door opened a reading still shows that the holder had been in the car
# The same holds for somebody who drove here, switched the ignition off and gets out: the readings jump about between -11
# and -32 then, and three seconds of near ones may never come (2026-12-24, the car stayed open).
ARRIVED_S = 300.0
# Walking up to the car shows as a sudden step from a slow plateau. A phone lying still rose at most 5 dB over its 10 s
# median in a thousand fast readings.
RISE_WINDOW_S = 10.0
RISE_MIN_DB = 7
RISE_MIN_SAMPLES = 3
RISE_FLOOR_BELOW_NEAR_DB = 3
# A phone lying still spikes onto the floor straight from its plateau now and then, while every walk up to the car came
# through readings within 3 dB of it.
RISE_PREVIOUS_S = 1.5
RISE_PREVIOUS_BELOW_FLOOR_DB = 3
# A car parked next to a house reads -15 from inside every few minutes, so the phone is asked whether it is being walked
# with before anything opens. A few steps are taken inside as well: they open only at the car's own door, which reads -6
# to -10, and a longer walk opens before.
STEPPED_ABOVE_NEAR_DB = 5
MOTION_FRESH_S = 1.0
HANDLE_FRESH_S = 3.0
HANDLE_POLL_S = .1
HANDLE_SIGNAL_S = 2.5
# The regular departure takes 11 to 13 s. A phone that says it is being walked with needs no such wait: three seconds of
# readings, taken every 0.2 s, that lie below the threshold and mostly well below it. Replayed departures lock 3 to 4 s
# after the last near reading this way, and hardly ever before it.
LEAVE_S = 3.0
LEAVE_MIN_SAMPLES = 7
LEAVE_MAX_ABOVE = .1
LEAVE_BELOW_FAR_DB = 3
LEAVE_ZONE_DB = 2
LEAVE_ASK_AGAIN_S = 4.0   # after no answer: the slower rule must not wait for a silent phone
LOCK_COOLDOWN_S = 10
LOCK_GRACE_S = 4
UNLOCK_COOLDOWN_S = 8
IDLE_MISS_MIN_PERIOD_S = .5
UNLOCK = DoorCommand.UNLOCK
LOCK = DoorCommand.LOCK
# The tool this grew out of, while it runs. The two must not run at once.
OLD_TOOL = Path("/sys/fs/cgroup/system.slice/wayon-system-phone-unlock.service")
LINK_ERROR = object()
CONNECT_NOT_READY = object()
PHONE_UNREACHABLE = (errno.EHOSTDOWN, errno.EHOSTUNREACH, errno.ETIMEDOUT)


def action_cooldown(action):
  return UNLOCK_COOLDOWN_S if action is UNLOCK else LOCK_COOLDOWN_S


def say(*words):
  cloudlog.info("phone_doors: " + " ".join(map(str, words)))


def obj(value):
  return value if isinstance(value, dict) else {}


def epoch(value):
  if not isinstance(value, str) or len(value) > 40:
    return None
  try:
    parsed = datetime.fromisoformat(value)
    return parsed.timestamp() if parsed.tzinfo is not None else None
  except (ValueError, OverflowError):
    return None


class Approach:
  def __init__(self, near, far):
    if not link_settings.valid_thresholds(near, far):
      raise ValueError("unmeasured system link thresholds")
    self.near, self.far = near, far
    self.awaiting_first_reading = True
    self.manual_lock_at = None
    self.reset()

  def reset(self):
    self._reset_signal()
    self._reset_loss_lock()
    self.seen_near = False
    self.missing_since = self.last_missing = None
    self.reacquired_at = None
    self.loss_departed = False
    self.presence_at = None
    self.history = deque()
    self.unlock_trigger = None
    self._clear_return()

  def record(self, now, value):
    """Keep the last seconds of authenticated readings, regular and fast, for the sudden-rise unlock."""
    while self.history and not 0 <= now - self.history[0][0] <= RISE_WINDOW_S:
      self.history.popleft()
    self.history.append((now, value))

  def rise_floor(self):
    return max(self.near - RISE_FLOOR_BELOW_NEAR_DB, self.far + 1)

  def sudden_rise(self, now, value):
    """A jump well above the last seconds' level onto the doorstep, before the near threshold is reached.

    Walking up to the car shows as one step from a slow plateau, while a phone lying still drifts slowly."""
    floor = self.rise_floor()
    if value < floor:
      return False
    recent = [reading for at, reading in self.history if 0 < now - at <= RISE_PREVIOUS_S]
    if not recent or recent[-1] < floor - RISE_PREVIOUS_BELOW_FLOOR_DB:
      return False
    prior = [reading for at, reading in self.history if 0 < now - at <= RISE_WINDOW_S]
    return len(prior) >= RISE_MIN_SAMPLES and value - median(prior) >= RISE_MIN_DB

  def present(self, now):
    """Whether the phone was at the car lately, so that its leaving may lock it."""
    return any(at is not None and now - at <= DEPARTURE_WINDOW_S for at in (self.near_at, self.presence_at))

  def leaving(self, now, value):
    """Whether the last seconds of readings, this one included, all but say that the phone left the car."""
    if self.manual_lock_at is not None or value > self.far:
      return False
    recent = [(at, reading) for at, reading in self.history if 0 < now - at <= LEAVE_S] + [(now, value)]
    readings = [reading for _at, reading in recent]
    return (len(recent) >= LEAVE_MIN_SAMPLES and now - recent[0][0] >= LEAVE_S - 2 * FAST_PERIOD_S and
            max(readings) < self.near and
            sum(reading > self.far for reading in readings) <= LEAVE_MAX_ABOVE * len(readings) and
            median(readings) <= self.far - LEAVE_BELOW_FAR_DB)

  def left(self):
    """The holder walked away: one lock for this visit. Opening again still needs the regular measured departure."""
    self.near_at = self.presence_at = None
    self._reset_loss_lock()

  def note_unlock(self, now):
    """An automatic unlock means the phone holder reached the car, even without a 3 s near run, so a
    later measured departure or signal loss may lock again."""
    if self.manual_lock_at is None:
      self.presence_at = self.loss_near_at = now
      self.seen_near = True

  def guard_reset(self, keep_presence=False):
    """The park guard blocked sampling: drop live evidence, optionally keeping a recent arrival."""
    presence = self.presence_at if keep_presence else None
    self.reset()
    if presence is not None:
      self.presence_at = self.loss_near_at = presence
      self.seen_near = True

  def _clear_return(self):
    self.return_at = self.return_sample_at = None
    self.return_misses = 0

  def _confirm_return(self, now):
    if self.manual_lock_at is None:
      self.return_at = self.return_sample_at = now
      self.return_misses = 0

  def _update_return(self, now, value, connect_not_ready):
    if self.return_at is None:
      return
    if (not 0 < now - self.return_sample_at <= ABSENCE_MAX_GAP or
        now - self.return_at > DEPARTURE_WINDOW_S or
        (value is LINK_ERROR and not connect_not_ready)):
      self._clear_return()
    elif value is None or connect_not_ready:
      self.return_misses += 1
      self.return_sample_at = now
      if self.return_misses > RETURN_MAX_MISSES:
        self._clear_return()
    elif self.return_misses:
      self.reacquired_at = now
      self._clear_return()
    else:
      self.return_sample_at = now

  def hold_after_local_lock(self, now):
    self.manual_lock_at = now
    self.armed = False
    self.far_at = self.reacquired_at = None
    self.presence_at = None
    self._clear_return()

  def _reset_signal(self):
    self.last = self.since = None
    self.band = None
    self.count = 0
    self.armed = False
    self.far_at = None
    self.near_at = None

  def _reset_loss_lock(self):
    self.loss_near_at = self.loss_since = None
    self.loss_count = 0

  def observe(self, now, value):
    return self.transition(now, value) is UNLOCK

  def worth_asking(self, now, value):
    """Whether this reading could unlock, so the phone should first say if it is being walked with."""
    return (self.manual_lock_at is None and
            (self.armed or self.reacquired_at is not None or self.last_missing is not None) and
            (value >= self.near or self.sudden_rise(now, value)))

  def handle_ready(self, now, value):
    """Whether the phone is close enough for a press of the door handle to count as its holder's."""
    recent = [reading for at, reading in self.history if 0 <= now - at <= HANDLE_SIGNAL_S]
    return max([value, *recent]) > self.far

  def note_handle(self):
    """The holder asked for the door at the car itself: a lock by hand no longer keeps it closed."""
    self.manual_lock_at = None
    self.unlock_trigger = "handle"
    self.armed = False
    self.reacquired_at = None
    self._clear_return()

  def transition(self, now, value, enable_lock=False, *, connect_not_ready=False, motion=None):
    """motion: what the phone says about itself. Only one that was walked here unlocks, and
    after a few steps only at the very door; None is a phone without the app."""
    self._update_return(now, value, connect_not_ready)
    if self.reacquired_at is not None and not 0 <= now - self.reacquired_at <= RETURN_CONFIRM_WINDOW_S:
      self.reacquired_at = None
    if value is None or value is LINK_ERROR:
      previous = self.last_missing if self.last_missing is not None else self.last
      self._reset_signal()
      if self.awaiting_first_reading or self.seen_near:
        if self.last_missing is None or not 0 < now - self.last_missing <= ABSENCE_MAX_GAP:
          self.missing_since = now
          self.loss_departed = False
        self.last_missing = now
      if value is LINK_ERROR:
        self.loss_departed = False
      if (value is LINK_ERROR or self.loss_near_at is None or
          not 0 < now - self.loss_near_at <= DEPARTURE_WINDOW_S or
          previous is None or not 0 < now - previous <= ABSENCE_MAX_GAP):
        self._reset_loss_lock()
      else:
        if self.loss_since is None:
          self.loss_since = previous
        self.loss_count += 1
        if self.loss_count >= 2 and now - self.loss_since >= DEPARTURE_CONFIRM_S:
          self._reset_loss_lock()
          self.presence_at = None
          self.loss_departed = True
          self._confirm_return(now)
          if enable_lock:
            return LOCK
      return None
    self.awaiting_first_reading = False
    self.loss_since = None
    self.loss_count = 0
    if self.last_missing is not None:
      if (0 < now - self.last_missing <= ABSENCE_MAX_GAP and
          (self.loss_departed or now - self.missing_since >= ABSENCE_CONFIRM_S)):
        self.reacquired_at = now
      self.missing_since = self.last_missing = None
    self.loss_departed = False
    if self.last is not None and not 0 < now - self.last <= MAX_GAP:
      self.reset()
    if self.far_at is not None and now - self.far_at > DEPARTURE_WINDOW_S:
      self.armed = False
    self.last = now
    band = "near" if value >= self.near else "far" if value <= self.far else None
    if band != self.band or self.since is None:
      self.band, self.since, self.count = band, now, 1
    else:
      self.count += 1
    if self.presence_at is not None and band != "far":
      # Still around the car after an automatic unlock: keep the walk-away lock armed.
      self.presence_at = self.loss_near_at = now
    rise = band != "near" and self.sudden_rise(now, value)
    self.record(now, value)
    at_door = value >= self.near + STEPPED_ABOVE_NEAR_DB
    if ((band == "near" or rise) and (motion in (None, WALKED) or motion == STEPPED and at_door) and
        self.manual_lock_at is None and
        (self.armed or self.reacquired_at is not None)):
      self.unlock_trigger = "rise" if rise else "near"
      self.armed = False
      self.reacquired_at = None
      self._clear_return()
      return UNLOCK
    if band is None or self.count < 3 or now - self.since < CONFIRM_S:
      return None
    if band == "far":
      if self.manual_lock_at is not None and now - max(self.since, self.manual_lock_at) >= DEPARTURE_CONFIRM_S:
        self.manual_lock_at = None
        self.reacquired_at = None
      if self.manual_lock_at is None:
        self.armed = True
        self.far_at = now
        self._confirm_return(now)
      if enable_lock and self.present(now) and now - self.since >= DEPARTURE_CONFIRM_S:
        self.left()
        return LOCK
    else:
      self.seen_near = True
      self.near_at = now
      self.loss_near_at = now
    return None

  def unlock_ready(self, now):
    """Whether a near sample at `now` would unlock, without touching band or departure evidence."""
    if self.manual_lock_at is not None:
      return False
    if self.reacquired_at is not None and 0 <= now - self.reacquired_at <= RETURN_CONFIRM_WINDOW_S:
      return True
    return (self.armed and self.last is not None and 0 <= now - self.last <= MAX_GAP and
            self.far_at is not None and now - self.far_at <= DEPARTURE_WINDOW_S)

  def still_near(self, now):
    return self.still_in_band(now, UNLOCK)

  def still_in_band(self, now, action):
    return self.band == ("near" if action is UNLOCK else "far") and self.last is not None and 0 <= now - self.last <= 2.5


class LockGrace:
  def __init__(self):
    self.reset()

  def reset(self):
    self.deadline = self.last = None
    self.deferred_until = None

  def defer_until(self, when):
    first = self.deferred_until is None
    self.deferred_until = max(when, self.deferred_until or when)
    return first

  def waiting(self, now):
    return self.deadline is not None and now < self.deadline

  def skip(self, now):
    """The holder is walking away for certain: lock now, or as soon as the cooldown allows."""
    self.deadline = self.last = now
    return LOCK

  def apply(self, now, value, action, approach):
    if self.deadline is not None:
      reason = None
      if value is LINK_ERROR or not 0 < now - self.last <= ABSENCE_MAX_GAP:
        reason = "evidence_interrupted"
      elif value is not None and value >= approach.near:
        reason = "returned_near"
      elif now > self.deadline + LOCK_COOLDOWN_S + ABSENCE_MAX_GAP:
        reason = "cooldown_expired"
      elif now >= self.deadline:
        if value is None or value <= approach.far:
          self.last = now
          if self.deferred_until is None or now >= self.deferred_until:
            return LOCK, None
        else:
          reason = "departure_not_confirmed"
      if reason is not None:
        self.reset()
        return (None if action is LOCK else action), "canceled: " + reason
      self.last = now
    if action is LOCK:
      if self.deadline is None:
        self.deadline, self.last = now + LOCK_GRACE_S, now
        return None, f"pending: grace={LOCK_GRACE_S:g}s"
      return None, None
    return action, None


class LocalLockEdge:
  def __init__(self, path=LOCAL_LOCK_STATE):
    self.path = path
    self.last_observed = 0
    self.last_locked = None
    self.auto_lock_at = None

  def external_lock(self, now):
    try:
      with self.path.open(encoding="utf-8") as stream:
        state = obj(json.loads(stream.read(4096)))
    except (OSError, ValueError):
      return False
    observed = epoch(state.get("observedAt"))
    locked = state.get("locked")
    if type(locked) is not bool or observed is None or observed <= self.last_observed:
      return False
    was_locked, self.last_locked = self.last_locked, locked
    self.last_observed = observed
    # The first state heard after a restart is not a change: the car merely woke, still locked.
    if not locked or was_locked is not False or not 0 <= now - observed <= LOCAL_LOCK_EDGE_MAX_AGE_S:
      return False
    expected = self.auto_lock_at is not None and self.auto_lock_at[0] <= observed <= self.auto_lock_at[1] + AUTO_LOCK_EDGE_WINDOW_S
    if expected:
      self.auto_lock_at = None
    return not expected


def car_heard_locked(path=None):
  """Whether the board last heard the doors locked. It listens to another bus than LocalLockEdge's source."""
  if by_phone.wanted():   # what a board that is gone heard last
    return False
  try:
    with (path or CAR_STATE).open(encoding="utf-8") as stream:
      return obj(obj(json.loads(stream.read(65536))).get("known")).get("lock") is True
  except (OSError, ValueError):
    return False


def standing():
  """Whether the manager said a moment ago that the car stands in P with its ignition on. Anything unknown is no."""
  try:
    state = obj(json.loads(STANDING_STATE.read_bytes()))
  except (OSError, ValueError):
    return False
  at = state.get("t")
  return type(at) in (int, float) and 0 <= time.monotonic() - at <= STANDING_FRESH_S and state.get("parked") is True


def door_switch():
  """(whether a door stands open, a mark that changes with every opening and closing)."""
  try:
    return DOOR_SWITCH.read_bytes().strip() == b"1", DOOR_SWITCH.stat().st_mtime_ns
  except OSError:
    return False, None


class Car:
  """The car is off, or stands in P with its ignition on and somebody has opened a door since it stopped.

  Until a door opens everybody is still inside and there is nothing to lock or open. The phone, which is just joining
  the car's own screen after a start, is then left alone.
  opened_at tells the monitor that somebody is getting out: with the ignition on, or within minutes of switching it off."""

  def __init__(self, messaging):
    panda = messaging.sub_sock("pandaStates", conflate=True)
    self.ignition = IgnitionGuard(lambda: messaging.recv_one_or_none(panda))
    self.idle_at = -math.inf     # when the car was last seen off or standing in P
    self.mark = None
    self.got_out = False
    self.opened_at = None        # taken by the monitor
    self.waiting = False         # standing in P, nobody has got out yet
    self.on_since = None
    self.arrived_at = -math.inf  # when the ignition was switched off after more than a moment
    self.arrived = False         # taken by the monitor
    self.off_mark = None

  def parked(self):
    now = time.monotonic()
    self.waiting = False
    if self.ignition():
      self._switched_off(now)
      self.idle_at, self.mark, self.got_out = now, None, False
      return True
    if self.ignition.reason not in ("not_offroad", "ignition_on"):
      return False
    is_open, mark = door_switch()
    if self.on_since is None:
      self.on_since, self.opened_at = now, None
    self.off_mark = mark
    if self.mark is None or now - self.idle_at > PARK_BLIP_S:   # just started, or driving: earlier doors say nothing
      self.mark, self.got_out, self.opened_at = mark, False, None
    if not standing():
      return False
    self.idle_at = now
    if not self.got_out and (is_open or mark != self.mark):
      self.got_out, self.opened_at = True, now
    self.waiting = not self.got_out
    return self.got_out

  def _switched_off(self, now):
    """Note a door that opens or closes in the minutes after the ignition was switched off."""
    is_open, mark = door_switch()
    if self.on_since is not None and now - self.on_since > PARK_BLIP_S:   # shorter is the car waking for a remote command
      self.arrived_at, self.arrived = now, True
      if is_open or mark is None:   # opened before the engine stopped; without a door switch the stop has to do
        self.opened_at = now
    if mark != self.off_mark and now - self.arrived_at <= ARRIVED_S:
      self.opened_at = now
    self.on_since, self.off_mark = None, mark


def door_check(command):
  """vehicle_check, which asks for the ignition to be off, or the car standing in P with it on."""
  reason = vehicle_check(command)
  return None if reason == "ignition_not_confirmed_off" and standing() else reason


def door_open(path=None):
  """Whether a door is known to stand open: somebody is still busy at the car."""
  try:
    if standing():   # LOCAL_LOCK_STATE is only kept up to date with the ignition off
      if door_switch()[0]:
        return True
    else:
      with open(path or LOCAL_LOCK_STATE, "rb") as stream:
        if obj(json.loads(stream.read(65536))).get("doorOpen") is True:
          return True
  except (OSError, ValueError):
    pass
  if by_phone.wanted():
    return False
  try:
    with open(CAR_STATE, "rb") as stream:
      return obj(obj(json.loads(stream.read(65536))).get("known")).get("trunk") is True
  except (OSError, ValueError):
    return False


class Handle:
  """Presses of an outside handle button on the locked car, passed on by b1_remote. Each counts once."""

  def __init__(self, path=HANDLE_STATE):
    self.path = path
    self.used = -math.inf

  def pressed(self, now):
    """When the button was pressed, or None. A car that opened by itself (its key is there) needs nothing."""
    try:
      with self.path.open(encoding="utf-8") as stream:
        state = obj(json.loads(stream.read(512)))
    except (OSError, ValueError):
      return None
    at = state.get("mono")
    if (type(at) not in (int, float) or not 0 <= now - at <= HANDLE_FRESH_S or at <= self.used or
        state.get("opened") is not False):
      return None
    return at

  def opened(self, press):
    """Whether the car opened by itself after this press."""
    try:
      with self.path.open(encoding="utf-8") as stream:
        state = obj(json.loads(stream.read(512)))
    except (OSError, ValueError):
      return False
    return state.get("mono") == press and state.get("opened") is True


class UnlockTiming:
  def __init__(self):
    self.samples = deque(maxlen=UNLOCK_TRACE_MAX_SAMPLES)
    self.last_blocked = None
    self.last_blocked_log = -math.inf

  def record(self, started, now, status, rssi, decision=None):
    while self.samples and now - self.samples[0][0] > UNLOCK_TRACE_WINDOW_S:
      self.samples.popleft()
    self.samples.append((now, round(now - started, 3), status, rssi, decision))

  def report(self, now, revision, outcome, vehicle_observed_at=None):
    samples = [[round(at - now, 3), duration, status, rssi, decision]
               for at, duration, status, rssi, decision in self.samples]
    trace = {"outcome": outcome, "revision": revision,
             "columns": ["offset_s", "sample_duration_s", "status", "rssi", "decision"], "samples": samples}
    if vehicle_observed_at is not None:
      trace["vehicle_observed_at"] = vehicle_observed_at
    say("unlock timing:", json.dumps(trace, separators=(",", ":")))

  def blocked(self, now, revision, reason):
    changed = self.last_blocked != reason
    self.last_blocked = reason
    if reason is not None and changed and now - self.last_blocked_log >= 20:
      self.last_blocked_log = now
      self.report(now, revision, reason)


HCITOOL_RSSI = re.compile(rb"RSSI return value:\s*(-?\d+)\s*")


async def read_link_rssi(address):
  proc = await asyncio.create_subprocess_exec("/usr/bin/hcitool", "rssi", address,
                                              stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL)
  try:
    output, _ = await asyncio.wait_for(proc.communicate(), 1)
  finally:
    if proc.returncode is None:
      with suppress(ProcessLookupError):
        proc.kill()
      await proc.wait()
  found = HCITOOL_RSSI.fullmatch(output) if proc.returncode == 0 else None
  return int(found[1]) if found and -128 <= int(found[1]) <= 126 else None


async def secure_sample(address, parked):
  if not parked():
    return LINK_ERROR
  try:
    with socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP) as link:
      link.setblocking(False)
      link.setsockopt(274, 4, SECURITY)  # SOL_BLUETOOTH / BT_SECURITY, secure-connections only
      try:
        await asyncio.wait_for(asyncio.get_running_loop().sock_connect(link, (address, 1)), 3)
      except TimeoutError:
        return None
      except OSError as error:
        if error.errno == errno.ENOTCONN:
          return CONNECT_NOT_READY
        return None if error.errno in PHONE_UNREACHABLE else LINK_ERROR
      if link.getsockopt(274, 4, 2) != struct.pack("BB", 4, 16) or not parked():
        return LINK_ERROR
      value = await read_link_rssi(address)
      return value if value is not None and parked() and link.getsockopt(274, 4, 2) == struct.pack("BB", 4, 16) else LINK_ERROR
  except (OSError, TimeoutError):
    return LINK_ERROR


def finish_door_action(action, execute, observed_at, *, unlock_allowed=None):
  if action not in (LOCK, UNLOCK):
    raise ValueError("invalid door action")

  def fresh():
    return (0 <= time.monotonic() - observed_at <= 2.5 and not diagnostic_waiting() and
            (not execute or link_settings.registered(PRIVATE_DIR) is not None))

  def check(command):
    if not fresh():
      return "observation_expired"
    if command is UNLOCK and unlock_allowed is not None and not unlock_allowed():
      return "local_lock_guard"
    reason = door_check(command)
    if not fresh():
      return "observation_expired"
    if command is UNLOCK and unlock_allowed is not None and not unlock_allowed():
      return "local_lock_guard"
    return reason

  def send_once(command):
    if not record_intent(PRIVATE_DIR, time.time(), command):
      return Result("rate_limited")
    reason = check(command)
    return Result(reason) if reason else send_command(command)

  with one_request(PRIVATE_DIR):
    return run_command(action, execute, check=check, send=send_once).state


def intent_name(action):
  return "system-unlock-last-intent" if action is UNLOCK else "system-lock-last-intent"


def intent_cooldown_left(directory, issued_at, action):
  try:
    previous = json.loads(read_private_file(directory, intent_name(action)))
  except FileNotFoundError:
    return 0
  if type(previous) not in (float, int) or not math.isfinite(previous):
    raise ValueError("invalid previous door attempt")
  if previous - issued_at > action_cooldown(action):
    return 0   # written by a clock that was ahead; it says nothing about a recent attempt
  return max(0, action_cooldown(action) - (issued_at - previous))


def record_intent(directory, issued_at, action=UNLOCK):
  # Reserve the attempt before dispatch; a timeout is not proof it failed.
  if intent_cooldown_left(directory, issued_at, action):
    return False
  with tempfile.NamedTemporaryFile(dir=directory, prefix=".unlock-", delete=False) as stream:
    temporary = Path(stream.name)
    try:
      stream.write(json.dumps(issued_at).encode("ascii"))
      stream.flush()
      os.fsync(stream.fileno())
      os.replace(temporary, directory / intent_name(action))
    finally:
      temporary.unlink(missing_ok=True)
  return True


async def monitor(car, address, approach, execute, enable_lock, profile_directory=None, revision=0, lock_edge=None,
                  ask_motion=None, handle=None, watch=None):
  last_attempt = {action: float("-inf") for action in (LOCK, UNLOCK)}
  lock_grace = LockGrace()
  timing = UnlockTiming() if execute else None
  paused = False
  fast_zone_at = None
  fast_mode = False
  last_full = -math.inf
  guard_blocked_at = None
  motion, motion_at = None, -math.inf
  walking, leave_asked_at, leave_ask_after = False, -math.inf, -math.inf
  leave_zone_at = None
  unlock_sent_at = -math.inf   # wall clock
  through_phone, gone = False, False
  owed_at = None   # when the phone was out of reach for its lock

  def already_locked():
    """Nothing opened the car since it was last seen locked, by both of its CAN buses. Locking it again only wakes it
    and blinks its hazards for nobody.
    With the ignition on neither source is current, and one lock too many is better than a car left open. Without the
    board there is only one source: good enough for a phone that lies near the car, not for one that is carried away."""
    return (not standing() and lock_edge is not None and lock_edge.last_locked is True and
            lock_edge.last_observed > unlock_sent_at and (not gone if through_phone else car_heard_locked()))

  async def rest(seconds):
    """Sleep, but wake at once when somebody presses a door handle."""
    if handle is None:
      return await asyncio.sleep(seconds)
    end = time.monotonic() + seconds
    while (left := end - time.monotonic()) > 0 and handle.pressed(time.monotonic()) is None:
      await asyncio.sleep(min(HANDLE_POLL_S, left))

  def fast_window(now):
    return (fast_zone_at is not None and 0 <= now - fast_zone_at <= FAST_HOLD_S and
            approach.unlock_ready(now) and now - last_attempt[UNLOCK] >= UNLOCK_COOLDOWN_S or
            leave_zone_at is not None and 0 <= now - leave_zone_at <= FAST_HOLD_S and may_lock(now))

  def may_lock(now):
    """A lock is still to come for this visit: not decided yet, or only waiting out its grace."""
    return approach.present(now) or lock_grace.waiting(now)

  def parked():
    nonlocal paused, guard_blocked_at
    car_parked = car.parked()
    diagnostic = car_parked and diagnostic_waiting()
    allowed = car_parked and not diagnostic
    at = time.monotonic()
    if not allowed:
      paused = True
      if guard_blocked_at is None:
        guard_blocked_at = at
        if execute:
          reason = "diagnostic" if diagnostic else getattr(getattr(car, "ignition", None), "reason", "unknown")
          say(f"park guard: blocked reason={reason} arrival={approach.presence_at is not None}")
      approach.guard_reset(keep_presence=at - guard_blocked_at <= PARK_BLIP_S)
      if lock_grace.deadline is not None:
        lock_grace.reset()
        if execute:
          say("lock canceled: park_guard")
    elif guard_blocked_at is not None:
      if execute:
        say(f"park guard: cleared after={at - guard_blocked_at:.1f}s arrival={approach.presence_at is not None}")
      guard_blocked_at = None
    return allowed

  def unlock_allowed():
    if lock_edge is not None and lock_edge.external_lock(time.time()):
      approach.hold_after_local_lock(time.monotonic())
      if execute:
        say("unlock held: local_lock")
    return approach.manual_lock_at is None

  while True:
    if profile_directory is not None:
      try:
        data, updated = link_settings.profile(profile_directory)
        if (updated, data["near"], data["far"]) != (revision, approach.near, approach.far):
          new_approach = Approach(data["near"], data["far"])
          new_approach.manual_lock_at = approach.manual_lock_at
          new_approach.presence_at = approach.presence_at
          approach = new_approach
          approach.awaiting_first_reading = False
          lock_grace.reset()
          fast_zone_at = leave_zone_at = None
          fast_mode = False
          if timing is not None:
            timing.samples.clear()
          revision = updated
          say(f"link thresholds applied: revision={revision} near={approach.near} far={approach.far}")
      except (OSError, ValueError):
        pass
    paused = False
    through_phone = watch is not None and by_phone.wanted()
    sample_started = time.monotonic()
    value = await secure_sample(address, parked)
    now = time.monotonic()
    connect_not_ready = value is CONNECT_NOT_READY
    retry_not_ready = connect_not_ready and not (approach.loss_count or lock_grace.deadline is not None)
    if connect_not_ready:
      value = LINK_ERROR
    permitted = parked() and not paused
    status = ("park_required" if not permitted else "not_seen" if value is None
              else "link_error" if value is LINK_ERROR else "received")
    if profile_directory is not None:
      try:
        link_settings.publish(revision, value if status == "received" else None, status)
      except (OSError, ValueError):
        pass
    if not permitted:
      fast_zone_at = leave_zone_at = None
      fast_mode = False
      if timing is not None:
        timing.record(sample_started, now, status, None)
        timing.blocked(now, revision, None)
      if through_phone:
        owed_at = None
        await watch.in_use()
      await asyncio.sleep(STANDING_POLL_S if getattr(car, "waiting", False) is True else 3)
      continue
    if getattr(car, "arrived", False) is True:
      car.arrived = False
      approach.manual_lock_at = None   # a lock by hand was for the visit before this drive
    opened_at = getattr(car, "opened_at", None)
    if isinstance(opened_at, float):
      # Somebody is getting out of the car. A phone this near was in it, where it reads 0 to -12, so its leaving may lock
      # the car. There is no time for three seconds of near readings.
      if now - opened_at > GOT_OUT_S:
        car.opened_at = None
      elif status == "received" and value >= approach.near:
        car.opened_at = None
        approach.note_unlock(now)
        if execute and approach.presence_at is not None:
          say(f"lock armed: got_out rssi={value}")
    press = handle.pressed(now) if handle is not None and status == "received" else None
    if ask_motion is not None and status == "received" and (press is not None or approach.worth_asking(now, value)):
      if not 0 <= now - motion_at <= MOTION_FRESH_S:
        levels = await ask_motion(address)
        motion = phone_motion.gait(levels)
        # The phone just answered over the same bonded link, so the reading is judged as of now.
        now = motion_at = time.monotonic()
        if execute:
          say(f"motion: {phone_motion.NAMES[motion]} rssi={value} handle={press is not None} levels={levels}")
    elif not 0 <= now - motion_at <= MOTION_FRESH_S:
      motion = None
    received = status == "received"
    if through_phone:
      watch.parked()
      if received and value > approach.far and approach.present(now) and await watch.at_the_car():
        now = time.monotonic()
      if lock_edge is not None:
        # From here on the phone may lock at any time, which is not somebody else locking the car.
        if not received and watch.on:
          lock_edge.auto_lock_at = time.time() - ABSENCE_MAX_GAP, time.time() + LOCK_BY_PHONE_S
        elif received and value >= approach.near:
          lock_edge.auto_lock_at = None
    gone = False
    if (enable_lock and ask_motion is not None and received and press is None and may_lock(now) and
        approach.leaving(now, value) and not door_open()):
      if now - leave_asked_at > MOTION_FRESH_S and now >= leave_ask_after:
        levels = await ask_motion(address)
        walking = phone_motion.in_step(levels)
        now = leave_asked_at = time.monotonic()
        leave_ask_after = now if levels else now + LEAVE_ASK_AGAIN_S
        if execute:
          say(f"leaving: walking={walking} rssi={value} levels={levels}")
      gone = walking and 0 <= now - leave_asked_at <= MOTION_FRESH_S
    if not received:
      fast_zone_at = leave_zone_at = None
    else:
      if value >= approach.near - FAST_ZONE_MARGIN_DB:
        fast_zone_at = now
      if enable_lock and ask_motion is not None and value <= approach.far + LEAVE_ZONE_DB:
        leave_zone_at = now
    if (fast_mode and received and press is None and not gone and now - last_full < FULL_SAMPLE_INTERVAL_S and
        not ((value >= approach.near or approach.sudden_rise(now, value)) and approach.unlock_ready(now))):
      # Extra reading between regular samples: only a qualifying near value may act, so band,
      # departure and lock evidence keep their regular cadence.
      if timing is not None:
        timing.record(sample_started, now, status, value, "fast")
      approach.record(now, value)
      fast_mode = fast_window(now)
      await rest(max(0.0, FAST_PERIOD_S - (now - sample_started)) if fast_mode
                 else max(0.0, RECEIVED_PERIOD_S - (now - last_full)))
      continue
    last_full = now
    last_edge = lock_edge.last_observed if timing is not None and lock_edge is not None else None
    unlock_allowed()
    action = approach.transition(now, value, enable_lock, connect_not_ready=connect_not_ready, motion=motion)
    action, lock_event = lock_grace.apply(now, value, action, approach)
    if gone and action is None:
      approach.left()
      action, lock_event = lock_grace.skip(now), "confirmed: walking_away"
    if owed_at is not None:
      if action is UNLOCK or approach.manual_lock_at is not None or received and value >= approach.near or now - owed_at > LOCK_BY_PHONE_S:
        owed_at = None
      elif action is None and received and value <= approach.far:
        action, lock_event = lock_grace.skip(now), "owed: in reach again"
    # A handle press opens only for a phone that says it was moved just now; no answer is not enough,
    # or anybody could open the car while the phone lies in a house next to it.
    if (press is not None and action is not UNLOCK and motion in (MOVED, STEPPED, WALKED) and
        approach.handle_ready(now, value)):
      approach.note_handle()
      action = UNLOCK
      if lock_grace.deadline is not None:
        lock_grace.reset()
        lock_event = "canceled: handle_pressed"
    if timing is not None:
      rssi = value if status == "received" else None
      reason = None
      if rssi is not None and rssi >= approach.near and action is not UNLOCK:
        reason = ("local_lock" if approach.manual_lock_at is not None else
                  "phone_not_walked" if motion not in (None, WALKED) and approach.unlock_ready(now) else "return_not_armed")
      timing.record(sample_started, now, "enotconn" if connect_not_ready else status, rssi,
                    "candidate" if action is UNLOCK else reason)
      timing.blocked(now, revision, reason)
      if (action is not UNLOCK and last_edge is not None and lock_edge.last_observed != last_edge and
          lock_edge.last_locked is False):
        timing.report(now, revision, "vehicle_unlock_observed", lock_edge.last_observed)
    if lock_event is not None and execute:
      say(f"lock {lock_event}")
    if action is not None and profile_directory is not None:
      try:
        data, active_revision = link_settings.profile(profile_directory)
        if (active_revision, data["near"], data["far"]) != (revision, approach.near, approach.far):
          continue
      except (OSError, ValueError):
        continue
    if action is LOCK and already_locked():
      lock_grace.reset()
      action = owed_at = None
      if execute:
        say("lock skipped: already_locked")
    if action is LOCK:
      try:
        remaining = max(last_attempt[LOCK] + LOCK_COOLDOWN_S - now,
                        intent_cooldown_left(PRIVATE_DIR, time.time(), LOCK) if execute else 0)
        if remaining > 0:
          if lock_grace.defer_until(now + remaining) and execute:
            say("lock waiting: cooldown")
          action = None
      except (ValueError, OSError) as error:
        lock_grace.reset()
        action = None
        say("lock unavailable:", type(error).__name__)
    if action is UNLOCK and now - last_attempt[action] < UNLOCK_COOLDOWN_S:
      if execute:
        say(f"{action.name.lower()} skipped: cooldown")
        timing.report(now, revision, "cooldown")
    elif action is not None and parked():
      previous = last_attempt[action]
      last_attempt[action] = now
      label = action.name.lower()
      try:
        if action is UNLOCK and execute:
          say(f"unlock dispatch: authenticated_rssi={value} trigger={approach.unlock_trigger}")
          jetson_nap.wake()   # it takes a few seconds, and so does getting in
        if action is LOCK and execute:
          trigger = "signal_loss" if value is None else "walked_away" if gone else "measured_departure"
          say(f"lock dispatch: trigger={trigger}")
        if action is UNLOCK and lock_edge is not None:
          unlock_sent_at = time.time()
        lock_started = time.time() if lock_edge is not None and action is LOCK and execute else None
        unlock_check = {"unlock_allowed": unlock_allowed} if lock_edge is not None and action is UNLOCK else {}
        if action is UNLOCK and press is not None:
          handle.used = press
          if approach.unlock_trigger == "handle":
            unlock_check = {"unlock_allowed": lambda: unlock_allowed() and not handle.opened(press)}
        result = await asyncio.to_thread(finish_door_action, action, execute, now, **unlock_check)
        say(f"{label} result:", result)
        if action is UNLOCK and result in ("done", "unknown"):
          # The car may now be open: re-arm the walk-away lock from this arrival.
          approach.note_unlock(now)
          if through_phone:
            watch.on = True   # it knows from the command itself
          if execute and approach.presence_at is not None:
            say("lock armed: after_auto_unlock")
        if timing is not None:
          # Lock traces show whether the holder was really walking away when the car locked.
          timing.report(now, revision, result if action is UNLOCK else f"lock_{result}")
        if action is LOCK:
          if through_phone:
            owed_at = now if result == by_phone.UNREACHABLE else None
            if result in ("done", "unknown"):
              watch.on = False   # it has taken this on, and the visit is over
            if lock_started is not None:
              lock_edge.auto_lock_at = lock_started, time.time() + LOCK_BY_PHONE_S
          elif result == "done" and lock_started is not None:
            lock_edge.auto_lock_at = lock_started, time.time()
          if result == "rate_limited":
            # The persisted guard rejected it before sending; keep watching for a near return.
            last_attempt[LOCK] = previous
            if lock_grace.defer_until(time.monotonic() + 1) and execute:
              say("lock waiting: cooldown")
          else:
            lock_grace.reset()
      except (ValueError, OSError, RuntimeError) as error:
        if action is LOCK:
          lock_grace.reset()
        say(f"{label} unavailable:", type(error).__name__)
    fast_mode = fast_window(now)
    if value is None and (approach.loss_count or lock_grace.deadline is not None):
      await rest(.5)
    elif value is None or retry_not_ready:
      # A timed-out connection already paced the retry; only throttle immediate failures.
      await rest(max(0.0, IDLE_MISS_MIN_PERIOD_S - (now - sample_started)))
    elif fast_mode:
      await rest(max(0.0, FAST_PERIOD_S - (now - sample_started)))
    else:
      await rest(3 if value is LINK_ERROR else RECEIVED_PERIOD_S)


async def follow(car, address):
  """Watch this phone until another one, or none, is registered."""
  data, revision = link_settings.profile(PRIVATE_DIR)
  say(f"watching: near={data['near']} far={data['far']} revision={revision}")
  watch = asyncio.create_task(monitor(car, address, Approach(data["near"], data["far"]), True, True, PRIVATE_DIR, revision,
                                      LocalLockEdge(), phone_motion.ask, Handle(), by_phone.Watch(address)))
  try:
    while link_settings.registered(PRIVATE_DIR) == address and not OLD_TOOL.exists():
      done, _ = await asyncio.wait({watch}, timeout=.5)
      if done:
        return watch.result()
  finally:
    watch.cancel()
    with suppress(asyncio.CancelledError):
      await watch


def take_over():
  """Stop the older tool where it runs; it is started once at boot, before or after this. Its files stay, so that a comma
  that goes back to older software has it again."""
  if OLD_TOOL.exists():
    subprocess.run(["sudo", "-n", "systemctl", "stop", OLD_TOOL.name], check=True, timeout=20)
    say("the older tool is stopped")


def main():
  from openpilot.cereal import messaging
  os.nice(15)
  car = Car(messaging)
  while True:
    try:
      take_over()
      address = link_settings.registered(PRIVATE_DIR)
      if address is not None:
        private_directory(PRIVATE_DIR)
        asyncio.run(follow(car, address))
        continue
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
      say("stopped:", type(error).__name__)
    time.sleep(3)


if __name__ == "__main__":
  main()
