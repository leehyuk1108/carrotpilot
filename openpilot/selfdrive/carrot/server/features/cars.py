import glob
import importlib
import os
from typing import Dict, List, Tuple

from aiohttp import web


SUPPORTED_CAR_GLOB = "/data/params/d/SupportedCars*"
# car_docs names whose first word is not the maker. CarSelected3 must keep the
# exact name (get_selected_car_platform matches doc.name), so only the group key
# changes. Without this "CT6-2019" showed up as its own maker in the car list.
MAKER_ALIASES = {
  "CT6-2019": "Cadillac",
}

SUPPORTED_CAR_BRANDS = (
  "hyundai",
  "gm",
  "toyota",
  "mazda",
  "ford",
  "volkswagen",
  "tesla",
)


def load_supported_cars() -> Tuple[List[str], Dict[str, List[str]]]:
  files = sorted(glob.glob(SUPPORTED_CAR_GLOB))
  makers: Dict[str, set] = {}

  for fp in files:
    try:
      with open(fp, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
          line = line.strip()
          if not line:
            continue
          parts = line.split(" ", 1)
          if len(parts) < 2:
            continue
          full = f"{parts[0]} {parts[1].strip()}"
          makers.setdefault(MAKER_ALIASES.get(parts[0], parts[0]), set()).add(full)
    except Exception:
      continue

  for brand in SUPPORTED_CAR_BRANDS:
    try:
      values = importlib.import_module(f"opendbc.car.{brand}.values")
      for platform in values.CAR:
        for doc in platform.config.car_docs:
          line = str(doc.name).strip()
          parts = line.split(" ", 1)
          if len(parts) < 2:
            continue
          maker = MAKER_ALIASES.get(parts[0], parts[0])
          makers.setdefault(maker, set()).add(line)
    except Exception:
      continue

  makers_sorted: Dict[str, List[str]] = {}
  for mk, s in makers.items():
    makers_sorted[mk] = sorted(s)

  return [os.path.basename(x) for x in files], makers_sorted


async def api_cars(request: web.Request) -> web.Response:
  try:
    sources, makers = load_supported_cars()
    return web.json_response({
      "ok": True,
      "sources": sources,
      "makers": makers,
    })
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500)


def register(app: web.Application) -> None:
  app.router.add_get("/api/cars", api_cars)
