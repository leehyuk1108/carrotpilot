"""The road map of the navigation models on this comma (navigation/road_map.py): when it comes by itself, and its state."""
import json
import os
from pathlib import Path
import subprocess
import threading

from openpilot.common import jetson_models
from openpilot.selfdrive.navigation.jetlink_demand import jetlink_map_demand
from openpilot.selfdrive.navigation.road_map import RoadMap

from .params import get_param_value


def network(command=None):
  """wifi (free, as the owner set it on the comma), guessed (NetworkManager takes it for free: most Wi-Fi, and some hotspots),
  metered, mobile or none. tools/jetlink/jetson_disk.py is for downloads the owner starts and takes more of them for free."""
  if command is None:
    from tools.jetlink.jetson_disk import run as command  # noqa: TID251 - top-level JetLink tools
  try:
    device = json.loads(command('ip', '-j', '-4', 'route', 'get', '1.1.1.1', timeout=5))[0]['dev']
    kind = command('nmcli', '-g', 'GENERAL.TYPE', 'device', 'show', device, timeout=8)
    metered = command('nmcli', '-g', 'GENERAL.METERED', 'device', 'show', device, timeout=8)
  except (OSError, ValueError, KeyError, IndexError, RuntimeError, subprocess.SubprocessError):
    return 'none'
  if kind not in ('wifi', 'ethernet'):
    return 'mobile'
  return {'no': 'wifi', 'no (guessed)': 'guessed'}.get(metered.strip(), 'metered') if kind == 'wifi' else 'metered'


def route(path=Path('/proc/net/route')):
  """The interface and the gateway of the way to the Internet: a change is seen every second without starting a program."""
  try:
    rows = [line.split() for line in path.read_text().splitlines()[1:]]
    return min((int(row[6]), row[0], row[2]) for row in rows if row[1] == row[7] == '00000000')[1:]
  except (OSError, ValueError, IndexError):
    return None


def driving():
  from tools.jetlink.image_download import driving as active  # noqa: TID251 - top-level JetLink tools
  return active()


def navigation_model():
  """Whether the owner drives with a model that reads the map: chosen for the Jetson, running there now, or an eGPU, whose own is one."""
  if any((jetson_models.MODELS.get((jetson_models.read(slot) or {}).get('sha')) or {}).get('nav') for slot in ('requested', 'approved')):
    return True
  return jetlink_map_demand() or get_param_value('UsbGpuHardwareSeen', False) is True


def korea():
  """The best this comma knows: its language, or the routes of TMAP and Naver Map from the phone."""
  return 'ko' in str(get_param_value('LanguageSetting', '') or '') or str(get_param_value('CarrotNaviSource', 0)) in ('1', '2')


def automatic():
  return korea() and navigation_model()


def missing():
  """A driver in Korea has neither this map nor the Mapbox key mapsd.py takes instead."""
  return korea() and ROAD_MAP.installed() in (None, 'broken') and not (os.environ.get('MAPBOX_TOKEN') or get_param_value('MapboxPublicKey', ''))


ROAD_MAP = RoadMap(network=network, route=route, driving=driving, automatic=automatic)


def start():
  threading.Thread(target=ROAD_MAP.run, name='road-map', daemon=True).start()
