"""While the driver holds the wheel against the steering, torque falls toward zero at least at the panda's per-message
rate (carcontroller.DriverOverrideRelease, Codex review 2026-12-17)."""
from collections import deque
from types import SimpleNamespace as NS

import pytest

import numpy as np

from opendbc.car import apply_driver_steer_torque_limits, structs
from opendbc.car.gm.values import CAR, DBC, CarControllerParams
from opendbc.car.gm.tests.test_display_speed import MemoryParams, runtime, build_cp, controller_state  # noqa: F401


def traverse_params():
  """With a driver's CustomSteerDeltaUp/Down 10/15 (the 33 Hz cars' own steps until 2026-12-21; +20/-25 since, which
  already release at the panda's rate)."""
  p = CarControllerParams(NS(carFingerprint=CAR.CHEVROLET_TRAVERSE))
  p.STEER_DELTA_UP, p.STEER_DELTA_DOWN = 10, 15
  return p


def test_release_uses_the_panda_rate_only_while_the_driver_overrides(runtime):
  p = traverse_params()
  assert p.STEER_DELTA_DOWN == 15 and p.PANDA_MAX_RATE_DOWN == 25
  c = runtime.controller
  # -1.5 Nm: the driver limit 300 + (65 - 150) * 4 is below zero
  assert c.driver_overrides(55, -1.5, p) and c.driver_overrides(-55, 1.5, p)
  assert apply_driver_steer_torque_limits(300, 55, -1.5, c.DriverOverrideRelease(p)) == 30
  assert apply_driver_steer_torque_limits(-300, -55, 1.5, c.DriverOverrideRelease(p)) == -30
  # no driver torque, or the driver turning the same way: the normal down step
  assert not c.driver_overrides(55, 0., p) and not c.driver_overrides(55, 1.5, p)
  assert apply_driver_steer_torque_limits(0, 55, 0., p) == 40
  # joystick ramps already release at 25
  assert c.DriverOverrideRelease(c.JoystickSteerRamp(p)).STEER_DELTA_DOWN == 25


def test_only_the_driver_counts_as_an_override(runtime):
  # Codex review 2 (2026-12-17)
  p = traverse_params()
  c = runtime.controller
  # a lower CustomSteerMax while +300 was sent: the comma's own clip, not the driver
  p.STEER_MAX = 200
  assert not c.driver_overrides(300, 0., p) and not c.driver_overrides(-300, 0., p)
  assert apply_driver_steer_torque_limits(300, 300, 0., p) == 285
  # -66 raw arrives as the Float32 -0.660000026 Nm; the panda's limit is exactly 296, not below it
  near = float(np.float32(-0.66))
  assert not c.driver_overrides(296, near, p) and not c.driver_overrides(-296, -near, p)
  assert c.driver_overrides(297, near, p) and c.driver_overrides(-297, -near, p)


def panda_driver_violations(messages, driver_samples, limits=CarControllerParams):
  """safety.h steer_torque_cmd_checks with the driver's torque for GM (TorqueDriverLimited): driver_limit_check over
  the last 6 driver samples (raw, 0.01 Nm), the 250 ms real-time check, and a violation resetting the references.
  driver_samples: [(ts_us, raw)] as the panda receives PSCMStatus."""
  violations, last, rt_last, rt_ts = [], 0, 0, 0
  window, si = deque([0] * 6, maxlen=6), 0
  for ts_us, torque in messages:
    while si < len(driver_samples) and driver_samples[si][0] <= ts_us:
      window.append(driver_samples[si][1])
      si += 1
    dmax = 300 + (65 + max(window)) * 4
    dmin = -300 + (-65 + min(window)) * 4
    highest = min(max(last, 0) + limits.PANDA_MAX_RATE_UP, max(last - limits.PANDA_MAX_RATE_DOWN, max(dmax, 0)))
    lowest = max(min(last, 0) - limits.PANDA_MAX_RATE_UP, min(last + limits.PANDA_MAX_RATE_DOWN, min(dmin, 0)))
    violation = not (lowest <= torque <= highest) or abs(torque) > 300
    last = torque
    violation |= not (min(rt_last, 0) - limits.PANDA_MAX_RT_DELTA <= torque <= max(rt_last, 0) + limits.PANDA_MAX_RT_DELTA)
    if ts_us - rt_ts > limits.PANDA_RT_INTERVAL_MS * 1000:
      rt_last, rt_ts = torque, ts_us
    if violation:
      violations.append((ts_us, torque))
      last, rt_last, rt_ts = 0, 0, ts_us
  return violations


def driver_trace(runtime, monkeypatch, candidate, up, down, push_ms, sign=1, sample_ms=100):
  class CustomParams(MemoryParams):
    def __init__(self, *args):
      super().__init__(*args)
      self.values.update({"CustomSteerDeltaUp": up, "CustomSteerDeltaDown": down})

  class NoLeadSubMaster:   # the camera-long setup builds GMAutoResume, which subscribes to radarState
    def __init__(self, services):
      self.msgs = {s: NS(leadOne=NS(status=False, dRel=0., vLead=0.), signalAssistAction=0) for s in services}

    def update(self, timeout=0):
      pass

    def __getitem__(self, service):
      return self.msgs[service]

  import opendbc.car.gm.auto_resume as auto_resume
  monkeypatch.setattr(runtime.controller, "Params", CustomParams)
  monkeypatch.setattr(auto_resume, "Params", CustomParams)
  monkeypatch.setattr(auto_resume.messaging, "SubMaster", NoLeadSubMaster)
  cp = build_cp(runtime, candidate)   # alpha: the SDGM camera-long setup the Traverse drives with
  controller = runtime.controller.CarController(DBC[candidate], cp)
  cc = structs.CarControl(enabled=True, latActive=True)
  state = controller_state()
  messages, samples, start = [], [], 1_000_000_000
  for tick in range(250):
    now = start + tick * 10_000_000
    t_ms = tick * 10
    if t_ms % sample_ms == 0:
      # the comma and the panda get the same PSCMStatus sample; the push shows from the first one after push_ms
      driver = -1.5 * sign if t_ms >= push_ms else 0.
      samples.append((t_ms * 1000, round(driver * 100)))
      state.out.steeringTorque = driver
    cc.actuators.torque = 0. if t_ms < 300 else float(sign)
    _, sends = controller.update(cc.as_reader(), state, now)
    state.loopback_lka_steering_cmd_updated = False
    for addr, data, _bus in sends:
      if addr == 0x180:
        torque = ((data[0] & 0x7) << 8) | data[1]
        messages.append((t_ms * 1000, torque - 2048 if torque & 0x400 else torque))
        state.loopback_lka_steering_cmd_ts_nanos = now
        state.loopback_lka_steering_cmd_updated = True
  return messages, samples


@pytest.mark.parametrize("sign", [1, -1])
@pytest.mark.parametrize("candidate,push_ms", [(CAR.CHEVROLET_TRAVERSE, 760), (CAR.CHEVROLET_TRAVERSE, 1000),
                                               (CAR.CHEVROLET_EQUINOX, 550)])
@pytest.mark.parametrize("down", [0, 15, 25])
def test_the_driver_holding_against_the_steering_stays_inside_the_panda_check(runtime, monkeypatch, candidate, push_ms,
                                                                               down, sign):
  # Codex review 2026-12-17: rise 20, default down step, -1.5 Nm from 760 ms; the commands at 1260-1320 ms broke the C check
  messages, samples = driver_trace(runtime, monkeypatch, candidate, 20, down, push_ms, sign)
  assert max(abs(t) for _, t in messages) > 100   # it did build up torque before the driver pushed
  assert messages[-1][1] == 0                      # and let go while the driver held on
  assert panda_driver_violations(messages, samples) == []
