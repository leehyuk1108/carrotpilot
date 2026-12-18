"""Panda path of the Bolt No-ACC with a comma pedal and BOLT_CC_PEDAL: the regen paddle (0xBD) and PRNDL2 (0x1F5) through
the stock-synced spoof of the Bolt ACC pedal path, and nothing else of that path. Compiles the production C hooks; no
USB, CAN device or vehicle I/O."""
import pytest

from opendbc.car.gm.values import GMSafetyFlags
from opendbc.safety.tests.test_gm_bolt_acc_pedal import (  # noqa: F401 (native is a fixture)
  BOLT_ACC_PEDAL, CANCEL, PADDLE_RELEASE, PEDAL_CC, STOCK_PADDLE, brake, button, fwd, native, prndl2, rx, sent, tx, use,
)

BOLT_CC_PEDAL = PEDAL_CC | int(GMSafetyFlags.BOLT_CC_PEDAL)
# What bolt_cc_paddle.py sends: RegenPaddle 2 in the top nibble of byte 0
PADDLE_PRESS = bytes([0x20, 0, 0, 0, 0, 0, 0])


@pytest.fixture
def safety(native):
  return use(native, BOLT_CC_PEDAL)


def spoof_active(lib):
  """The paddle path is on when a buffered release follows the next stock 0xBD."""
  lib.gm_test_sent_clear()
  tx(lib, 0xBD, PADDLE_RELEASE)
  rx(lib, 0xBD, STOCK_PADDLE)
  return sent(lib) == [(0xBD, 0, PADDLE_RELEASE)]


@pytest.mark.parametrize('param,active', [
  (BOLT_CC_PEDAL, True),
  (PEDAL_CC, False),                                                     # without the bit: unchanged, no paddle
  (BOLT_CC_PEDAL & ~int(GMSafetyFlags.PEDAL_LONG), False),
  (BOLT_CC_PEDAL & ~int(GMSafetyFlags.GAS_INTERCEPTOR), False),
  (BOLT_CC_PEDAL & ~int(GMSafetyFlags.NO_ACC), False),
  (BOLT_CC_PEDAL & ~int(GMSafetyFlags.HW_CAM), False),
  (BOLT_CC_PEDAL | int(GMSafetyFlags.HW_CAM_LONG), False),
  (BOLT_CC_PEDAL | int(GMSafetyFlags.CC_LONG), False),
  (BOLT_CC_PEDAL | int(GMSafetyFlags.HW_SDGM), False),
  (BOLT_CC_PEDAL | int(GMSafetyFlags.HW_ASCM_LONG), False),
  (BOLT_CC_PEDAL | int(GMSafetyFlags.HW_ASCM_INT), False),
  (BOLT_CC_PEDAL | int(GMSafetyFlags.ASCM_INT_C9_BRAKE), False),
])
def test_path_needs_every_bit(native, param, active):
  assert spoof_active(use(native, param)) == active


def test_path_isolated_over_every_param(native):
  """Only the Bolt No-ACC pedal bits plus BOLT_CC_PEDAL, with nothing else but NO_CAMERA, EV, MANUAL_AUTO_HOLD or bit
  15, turn the paddle on this path (ALLOW_DEBUG build, where the camera-long bit counts too). The Bolt ACC pedal path
  spoofs the paddle too; it is told apart by keeping the ECM cruise status (0x3D1) from the camera."""
  # bit 15 is unused by the GM panda, which ignores it as the Bolt ACC pedal path's own isolation test does
  harmless = int(GMSafetyFlags.NO_CAMERA | GMSafetyFlags.EV | GMSafetyFlags.MANUAL_AUTO_HOLD) | (1 << 15)

  def this_path(param):
    lib = use(native, param)
    return spoof_active(lib) and fwd(lib, 0x3D1, 0) == 2

  mismatches = [param for param in range(1 << 16) if this_path(param) != ((param & ~harmless) == BOLT_CC_PEDAL)]
  assert mismatches == []


def test_both_bits_is_the_acc_path_only(native):
  lib = use(native, BOLT_CC_PEDAL | int(GMSafetyFlags.BOLT_ACC_PEDAL))
  lib.set_controls_allowed(True)
  assert tx(lib, 0x315, brake(100))   # the ACC path's friction brake: that path, not this one


def test_allowlist_is_the_no_acc_one_plus_paddle(safety):
  safety.set_controls_allowed(True)
  for address, bus, data in ((0x180, 0, bytes(4)), (0x200, 0, bytes(6)), (0x184, 2, bytes(8))):
    assert tx(safety, address, data, bus), hex(address)
  # none of the Bolt ACC pedal path's own frames
  assert not tx(safety, 0x315, brake(100))
  assert not tx(safety, 0x370, bytes(6))
  for address, length in ((0x2CB, 8), (0x2CD, 5), (0x3D1, 8)):
    assert not tx(safety, address, bytes(length)), hex(address)


def test_buttons_unchanged(safety):
  safety.set_cruise_engaged_prev(False)
  assert tx(safety, 0x1E1, button(3))           # SET passes as on the No-ACC pedal path
  assert not tx(safety, 0x1E1, button(CANCEL))  # CANCEL only with the cruise bit
  safety.set_cruise_engaged_prev(True)
  assert tx(safety, 0x1E1, button(CANCEL))


def test_host_paddle_frames_are_never_sent_directly(safety):
  safety.set_controls_allowed(True)
  assert not tx(safety, 0xBD, PADDLE_PRESS)
  assert not tx(safety, 0x1F5, prndl2(7))
  assert sent(safety) == []


def test_press_follows_each_stock_frame(safety):
  safety.set_controls_allowed(True)
  tx(safety, 0xBD, PADDLE_PRESS)
  tx(safety, 0x1F5, prndl2(7))
  rx(safety, 0xBD, STOCK_PADDLE)
  rx(safety, 0x1F5, prndl2(6))
  assert sent(safety) == [(0xBD, 0, PADDLE_PRESS), (0x1F5, 0, prndl2(7))]


def test_apply_needs_controls(safety):
  safety.set_controls_allowed(False)
  tx(safety, 0xBD, PADDLE_PRESS)
  tx(safety, 0x1F5, prndl2(7))
  rx(safety, 0xBD, STOCK_PADDLE)
  rx(safety, 0x1F5, prndl2(6))
  assert sent(safety) == []


def test_stale_press_is_rejected_once_controls_are_off(safety):
  safety.set_controls_allowed(True)
  tx(safety, 0xBD, PADDLE_PRESS)
  safety.set_controls_allowed(False)
  rx(safety, 0xBD, STOCK_PADDLE)
  assert sent(safety) == []
  assert safety.gm_test_sent_rejected_count() == 1


def test_driver_paddle_disengages_and_is_never_covered(safety):
  safety.set_controls_allowed(True)
  tx(safety, 0xBD, PADDLE_RELEASE)
  tx(safety, 0x1F5, prndl2(6))
  rx(safety, 0xBD, PADDLE_PRESS)               # the driver pulls the real paddle
  assert not safety.get_controls_allowed()
  rx(safety, 0x1F5, prndl2(6))
  rx(safety, 0xBD, STOCK_PADDLE)
  assert sent(safety) == []                    # both feeds were dropped


@pytest.mark.parametrize('address,bus,destination', [(0x3D1, 0, 2), (0x370, 2, 0), (0x315, 2, 0), (0xBD, 0, 2)])
def test_forwarding_unchanged(safety, address, bus, destination):
  assert fwd(safety, address, bus) == destination


def test_acc_pedal_path_unchanged(native):
  lib = use(native, BOLT_ACC_PEDAL)
  lib.set_controls_allowed(True)
  assert tx(lib, 0x315, brake(100))
  assert fwd(lib, 0x3D1, 0) == -1
