"""The road map of the navigation models on this comma (navigation/road_map.py): when it comes by itself, and its state."""
import json
import threading

from openpilot.common import jetson_models
from openpilot.selfdrive.navigation.road_map import RoadMap

from .params import get_param_value


def network():
  from tools.jetlink.jetson_disk import network as active  # noqa: TID251 - top-level JetLink tools
  return active()


def driving():
  from tools.jetlink.image_download import driving as active  # noqa: TID251 - top-level JetLink tools
  return active()


def navigation_model():
  """Whether the owner drives with a model that reads the map: chosen for the Jetson, running there, or an eGPU, whose own is one."""
  if any((jetson_models.MODELS.get((jetson_models.read(slot) or {}).get('sha')) or {}).get('nav') for slot in ('requested', 'approved')):
    return True
  try:
    if json.loads(jetson_models.jetlink_status.MODEL_STATUS.read_text()).get('nav_model') is True:
      return True
  except (OSError, ValueError, AttributeError):
    pass
  return get_param_value('UsbGpuHardwareSeen', False) is True


def automatic():
  korean = 'ko' in str(get_param_value('LanguageSetting', '') or '')
  phone = str(get_param_value('CarrotNaviSource', 0)) in ('1', '2')  # the routes of TMAP and Naver Map
  return (korean or phone) and navigation_model()


def missing():
  """No map for a navigation model that asks for one: neither ours nor a Mapbox key."""
  return ROAD_MAP.installed() is None and not get_param_value('MapboxPublicKey', '')


ROAD_MAP = RoadMap(network=network, driving=driving, automatic=automatic)


def start():
  threading.Thread(target=ROAD_MAP.run, name='road-map', daemon=True).start()
