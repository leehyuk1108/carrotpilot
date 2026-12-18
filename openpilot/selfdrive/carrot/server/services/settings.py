import json
import os
from typing import Any, Dict, List, Tuple

from ..config import DEFAULT_SETTINGS_PATH
from openpilot.selfdrive.carrot.cruise_gap import supported_gap_levels
from openpilot.common.vehicle_dynamics import vehicle_spec_defaults


# mtime-based cache for carrot_settings.json
# - "path" is mutated by carrot_server.py at startup if --settings is passed
# - "mtime" tracks the last loaded file mtime so reload happens only on change
settings_cache: dict = {
  "path": DEFAULT_SETTINGS_PATH,
  "mtime": 0,
  "data": None,        # full json
  "groups": None,      # {group: [param,...]}
  "by_name": None,     # {name: param}
  "groups_list": None, # [{group, egroup, count}, ...]
  "categories": None,  # 대>중>소 트리 ([{id,ko,en,zh,groups:[...]}]) or None when no "menu"
}


def _param_text(value) -> str:
  if isinstance(value, bytes):
    return value.decode("utf-8", errors="ignore").strip()
  return str(value or "").strip()


def current_vehicle_brand(params=None) -> str:
  """Return the opendbc brand for the currently fingerprinted vehicle."""
  if params is None:
    from .params import HAS_PARAMS, Params
    if not HAS_PARAMS or Params is None:
      return ""
    params = Params()

  try:
    cp_bytes = params.get("CarParamsPersistent")
    if cp_bytes:
      from openpilot.cereal import car, messaging
      brand = _param_text(messaging.log_from_bytes(cp_bytes, car.CarParams).brand).lower()
      if brand:
        return brand
  except Exception:
    pass

  # CarName is available after fingerprinting and keeps the settings UI safe
  # if a damaged or older CarParamsPersistent value cannot be decoded.
  try:
    car_name = _param_text(params.get("CarName")).upper()
  except Exception:
    car_name = ""
  if car_name.startswith(("HYUNDAI", "KIA", "GENESIS")):
    return "hyundai"
  return ""


def read_settings_file(path: str) -> Dict[str, Any]:
  with open(path, "r", encoding="utf-8") as f:
    return json.load(f)


def group_index(settings: Dict[str, Any]) -> Tuple[Dict[str, list], Dict[str, Dict[str, Any]], List[Dict[str, Any]]]:
  groups: Dict[str, list] = {}
  by_name: Dict[str, Dict[str, Any]] = {}
  groups_list: List[Dict[str, Any]] = []

  params = settings.get("params", [])
  for p in params:
    g = p.get("group", "기타")
    if g == "기타":
        if "egroup" not in p: p["egroup"] = "Other"
        if "cgroup" not in p: p["cgroup"] = "其他"

    groups.setdefault(g, []).append(p)
    n = p.get("name")
    if n:
      by_name[n] = p

  # group list with egroup/cgroup guess
  for g, items in groups.items():
    egroup = None
    cgroup = None
    for it in items:
      if not egroup and it.get("egroup"):
        egroup = it.get("egroup")
      if not cgroup and it.get("cgroup"):
        cgroup = it.get("cgroup")
      if egroup and cgroup:
        break
    groups_list.append({
      "group": g,
      "egroup": egroup,
      "cgroup": cgroup,
      "count": sum(1 for item in items if not item.get("detail_parent") and not item.get("search_only")),
    })

  return groups, by_name, groups_list


def _label(node: Dict[str, Any]) -> Dict[str, Any]:
  return {"ko": node.get("ko"), "en": node.get("en"), "zh": node.get("zh")}


def build_menu_categories(data: Dict[str, Any], by_name: Dict[str, Dict[str, Any]]) -> List[Dict[str, Any]] | None:
  """Build the 대>중>소 tree from the optional top-level "menu" block.

  Returns None when no "menu" is present so the frontend falls back to the
  flat group_index view. Leaf "items" carry param *names* only; the frontend
  resolves definitions from items_by_group to avoid duplicating param data.

  Shape:
    [ {id, ko, en, zh,
       groups: [ {id, ko, en, zh, count,
                  sections: [ {id, ko, en, zh, items:[name,...]} ]} ]} ]

  A 중-group whose menu node holds params directly (no nested "groups") is
  normalized to a single label-less section.
  """
  menu = data.get("menu")
  if not menu:
    return None

  def join_labels(nodes: List[Dict[str, Any]], key: str) -> str | None:
    parts = [str(n.get(key) or "").strip() for n in nodes]
    parts = [p for p in parts if p]
    return " · ".join(parts) if parts else None

  def sections_from(nodes: List[Dict[str, Any]], parents: List[Dict[str, Any]] | None = None) -> List[Dict[str, Any]]:
    sections: List[Dict[str, Any]] = []
    parents = parents or []
    for node in nodes:
      path = parents + [node]
      children = node.get("groups") or []
      if children:
        sections.extend(sections_from(children, path))
        continue
      items = [n for n in node.get("params", []) if n in by_name]
      if not items:
        continue
      sections.append({
        "id": "__".join(str(n.get("id") or "") for n in path if n.get("id")),
        "ko": join_labels(path, "ko"),
        "en": join_labels(path, "en"),
        "zh": join_labels(path, "zh"),
        "items": items,
      })
    return sections

  cats: List[Dict[str, Any]] = []
  for cat in menu:
    groups_out: List[Dict[str, Any]] = []
    for grp in cat.get("groups", []):
      if "groups" in grp:
        sections = sections_from(grp["groups"])
      else:
        # params directly under the 중-group → single label-less section
        sections = [{"id": grp.get("id"), "ko": None, "en": None, "zh": None,
                     "items": [n for n in grp.get("params", []) if n in by_name]}]
      count = sum(
        1
        for section in sections
        for name in section["items"]
        if not by_name[name].get("detail_parent") and not by_name[name].get("search_only")
      )
      groups_out.append({**_label(grp), "id": grp.get("id"), "count": count, "sections": sections})
    cats.append({**_label(cat), "id": cat.get("id"), "groups": groups_out})
  return cats


def filter_settings_catalog_for_brand(
  groups: Dict[str, list],
  groups_list: List[Dict[str, Any]],
  categories: List[Dict[str, Any]] | None,
  brand: str,
  *,
  hidden_settings: frozenset[str] = frozenset(),
) -> tuple[Dict[str, list], List[Dict[str, Any]], List[Dict[str, Any]] | None, set[str]]:
  """Return a catalog view without restricted or legacy read-only controls.

  The process cache remains brand-neutral because the same server helpers are
  also used by tests and tools. Filtering copies only the response structures
  that need changes and never mutates the cached source catalog.
  """
  normalized_brand = str(brand or "").strip().lower()
  hidden_names = {
    str(item.get("name"))
    for items in groups.values()
    for item in items
    if item.get("name") in hidden_settings or (normalized_brand and normalized_brand in {
      str(hidden_brand).strip().lower()
      for hidden_brand in item.get("hidden_brands", [])
    })
  }
  if not hidden_names:
    return dict(groups), list(groups_list), categories, set()

  filtered_groups = {
    group: [item for item in items if item.get("name") not in hidden_names]
    for group, items in groups.items()
  }
  detail_names = {
    str(item.get("name"))
    for items in filtered_groups.values()
    for item in items
    if item.get("detail_parent")
  }
  search_only_names = {
    str(item.get("name"))
    for items in filtered_groups.values()
    for item in items
    if item.get("search_only")
  }
  filtered_groups_list = [
    {
      **group,
      "count": sum(
        1 for item in filtered_groups.get(group.get("group"), [])
        if not item.get("detail_parent") and not item.get("search_only")
      ),
    }
    for group in groups_list
  ]

  filtered_categories = None
  if categories is not None:
    # Build only surviving branches. Labels are immutable and shared with the process cache.
    filtered_categories = []
    for category in categories:
      visible_groups = []
      for group in category.get("groups", []):
        visible_sections = []
        for section in group.get("sections", []):
          items = [name for name in section.get("items", []) if name not in hidden_names]
          if items:
            visible_sections.append({**section, "items": items})
        count = sum(
          1
          for section in visible_sections
          for name in section["items"]
          if name not in detail_names and name not in search_only_names
        )
        if count:
          visible_groups.append({**group, "sections": visible_sections, "count": count})
      if visible_groups:
        filtered_categories.append({**category, "groups": visible_groups})

  return filtered_groups, filtered_groups_list, filtered_categories, hidden_names


def current_max_gap_levels(params=None) -> int:
  if params is None:
    from .params import HAS_PARAMS, Params
    if not HAS_PARAMS or Params is None:
      return 4
    params = Params()
  try:
    return supported_gap_levels(params.get_int("LongitudinalPersonalityMax"))
  except Exception:
    return 3


def current_vehicle_spec_defaults(params=None) -> dict:
  if params is None:
    from .params import HAS_PARAMS, Params
    if not HAS_PARAMS or Params is None:
      return {}
    params = Params()
  try:
    raw = params.get("CarParamsPersistent")
    if raw:
      from openpilot.cereal import car
      with car.CarParams.from_bytes(raw) as cp:
        return vehicle_spec_defaults(cp)
  except Exception:
    pass
  return {}


def _nnff_facts(car_name: str, eps_firmware: str) -> dict:
  """Whether the NNFF toggle can change this car's steering (opendbc.car.interfaces decides it the same way).

  nnff_model: a model, or the car's substitute, exists, as get_params() looks it up with NNFF on.
  comma_nn_first: the car steers with comma's own neural feedforward whatever the toggle says.
  """
  facts: dict = {}
  try:
    from opendbc.car import interfaces
  except Exception:
    return facts
  try:
    facts["nnff_model"] = interfaces.get_nn_model_path(car_name, eps_firmware, allow_substitute=True) is not None
  except Exception:
    pass
  try:
    with open(interfaces.NEURAL_PARAMS_PATH, encoding="utf-8") as f:
      comma_nn = car_name in json.load(f)
    facts["comma_nn_first"] = comma_nn and car_name not in interfaces.NNFF_OVER_COMMA_NN
  except Exception:
    pass
  return facts


def vehicle_facts_from_car_params(cp) -> dict:
  """Facts about the car the comma last started with, for the settings' inactive_when rules.

  A fact that cannot be read is left out, so a rule that needs it stays unknown and the setting stays usable.
  """
  facts: dict = {}
  car_name = _param_text(getattr(cp, "carFingerprint", "")).upper()
  brand = _param_text(getattr(cp, "brand", "")).lower()
  if not car_name:
    return facts
  facts["car"] = car_name
  if brand:
    facts["brand"] = brand
  try:
    steer = str(cp.steerControlType)
    facts["steer_control"] = "angle" if steer == "angle" else "torque"
    # The lateral controller controlsd built at that start (it is rebuilt from these CarParams every start).
    facts["lateral"] = "angle" if steer == "angle" else str(cp.lateralTuning.which())
  except Exception:
    pass
  for fact, field in (("op_long", "openpilotLongitudinalControl"), ("pcm_cruise", "pcmCruise"),
                      ("radar_unavailable", "radarUnavailable")):
    try:
      facts[fact] = bool(getattr(cp, field))
    except Exception:
      pass
  try:
    facts["flags"] = int(cp.flags)
  except Exception:
    pass
  try:
    # The same text the car interface matches models with (str() of the bytes, as interfaces.py does)
    eps_firmware = str(next((fw.fwVersion for fw in cp.carFw if fw.ecu == "eps"), ""))
  except Exception:
    eps_firmware = ""
  facts.update(_nnff_facts(car_name, eps_firmware))
  return facts


_vehicle_facts_cache: dict = {"raw": None, "facts": {}}


def current_vehicle_facts(params=None) -> dict:
  if params is None:
    from .params import HAS_PARAMS, Params
    if not HAS_PARAMS or Params is None:
      return {}
    params = Params()
  try:
    raw = params.get("CarParamsPersistent")
  except Exception:
    raw = None
  if not raw:
    return {}
  if raw == _vehicle_facts_cache["raw"]:
    return dict(_vehicle_facts_cache["facts"])
  try:
    from openpilot.cereal import car
    with car.CarParams.from_bytes(raw) as cp:
      facts = vehicle_facts_from_car_params(cp)
  except Exception:
    return {}
  _vehicle_facts_cache.update({"raw": raw, "facts": facts})
  return dict(facts)


def with_vehicle_spec_defaults(cache_parts: tuple, defaults: dict) -> tuple:
  data, groups, by_name, groups_list = cache_parts
  changed = {
    name: {**setting, "default": defaults.get(name)}
    for name, setting in by_name.items() if setting.get("vehicle_default")
  }
  if not changed:
    return cache_parts

  def adapted(items):
    return [changed.get(item.get("name"), item) for item in items]

  return (
    {**data, "params": adapted(data["params"])},
    {group: adapted(items) for group, items in groups.items()},
    {**by_name, **changed},
    groups_list,
  )


def with_vehicle_gap_limits(cache_parts: tuple, maximum: int) -> tuple:
  data, groups, by_name, groups_list = cache_parts
  setting = by_name.get("CruiseGapLevels")
  if setting is None:
    return cache_parts
  maximum = supported_gap_levels(maximum)
  setting = {**setting, "max": maximum, "default": maximum,
             "options": {locale: options[:maximum - 1] for locale, options in setting["options"].items()}}
  # Keep the process cache neutral when vehicle identification changes.
  def adapted(items):
    return [setting if item.get("name") == "CruiseGapLevels" else item for item in items]
  return (
    {**data, "params": adapted(data["params"])},
    {group: adapted(items) for group, items in groups.items()},
    {**by_name, "CruiseGapLevels": setting},
    groups_list,
  )


def get_settings_cached() -> Tuple[Dict[str, Any], Dict[str, list], Dict[str, Dict[str, Any]], List[Dict[str, Any]]]:
  path = settings_cache["path"]
  st = os.stat(path)
  mtime = int(st.st_mtime)
  if settings_cache["data"] is None or settings_cache["mtime"] != mtime:
    data = read_settings_file(path)
    groups, by_name, groups_list = group_index(data)
    settings_cache.update({
      "mtime": mtime,
      "data": data,
      "groups": groups,
      "by_name": by_name,
      "groups_list": groups_list,
      "categories": build_menu_categories(data, by_name),
    })
  return with_vehicle_spec_defaults(with_vehicle_gap_limits((
    settings_cache["data"],
    settings_cache["groups"],
    settings_cache["by_name"],
    settings_cache["groups_list"],
  ), current_max_gap_levels()), current_vehicle_spec_defaults())
