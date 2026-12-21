"""Prefer the comma at ACC startup on P3768. Fall back to dual role for a PC or an absent cable."""
from pathlib import Path
import sys
import time

ROLE = Path('/sys/class/usb_role/usb2-0-role-switch/role')
DEVICES = Path('/sys/bus/usb/devices')


def comma_attached(role=ROLE, devices=DEVICES):
  try:
    if role.read_text().strip() != 'host':
      return False
    for entry in devices.glob('*-*'):
      if ':' in entry.name:
        continue
      try:
        if ((entry / 'idVendor').read_text().strip(), (entry / 'idProduct').read_text().strip()) == ('1209', '0001'):
          return True
      except OSError:
        continue
  except OSError:
    pass
  return False


def prefer_comma(policy, driver, attached=comma_attached, clock=time.monotonic, sleep=time.sleep):
  policy.validate_platform()
  with policy.policy_lock():
    io = policy.SysfsPolicy(policy.wait_ready())
    policy.assert_inference_stopped()
    if attached():
      return 'already connected'
    try:
      driver.select_host()
      until = clock() + 8.
      while clock() < until:
        if attached():
          return 'comma host'
        sleep(.1)
    except (OSError, ValueError) as error:
      print('USB-C preference failed:', type(error).__name__, flush=True)
    policy.apply_policy(io, 'auto')
    return 'dual role'


if __name__ == '__main__':
  sys.path[:0] = ['/opt/hl-jetson-usb', '/opt/hl-cluster/tools/jetlink']
  import usbc_policy
  import usbc_host
  print('ACC USB-C:', prefer_comma(usbc_policy, usbc_host), flush=True)
