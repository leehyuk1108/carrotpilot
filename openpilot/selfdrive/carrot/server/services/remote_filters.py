"""What a remote access page may see of answers that also serve the local page.

Shared by the remote gate (JSON APIs) and the index page bootstrap, so both trim the same fields.
See docs/carrot_remote_access_20261129.md.
"""
from __future__ import annotations

import re

# Device fields a remote page may read besides catalog settings: what the device page shows. No secrets, no serial.
REMOTE_EXTRA_READ_PARAMS = frozenset({
  "DeviceType", "DongleId", "LanguageSetting", "SoftwareMenu", "IsMetric", "IsOnroad", "IsOffroad",
  "UpdateAvailable", "UpdateFailedCount", "UpdaterAvailableBranches", "UpdaterCurrentDescription",
  "UpdaterFetchAvailable", "UpdaterNewDescription", "UpdaterState", "UpdaterTargetBranch", "LastUpdateTime",
  "GitBranch", "ExperimentalMode", "ExperimentalModeConfirmed", "OpenpilotEnabledToggle", "IsLdwEnabled",
  "DisengageOnAccelerator", "AlwaysOnDM", "RecordFront", "RecordAudio", "AlphaLongitudinalEnabled",
  "LongitudinalManeuverMode", "JoystickDebugMode", "AdbEnabled", "SshEnabled", "CarrotVisionEnabled", "ClusterHud",
  "LongitudinalPersonality",
})

# Web settings that hold upload/map URLs (which may embed credentials), support access or auto update.
_WEB_SETTINGS_PRIVATE = re.compile(r"url|support_|upload|auto_update", re.IGNORECASE)


def is_private_web_setting(key) -> bool:
  return bool(_WEB_SETTINGS_PRIVATE.search(str(key)))


# Log upload answers carry the saved upload URL (which may embed credentials) in several places: remoteBasePath,
# results[].remotePath, shareText, the job log, webComplete/discord answers and raw exception text. A remote page
# gets an explicit allow-list of fields instead, and errors only when they are one of the route's own fixed messages.
_UPLOAD_SAFE_ERRORS = frozenset({
  "invalid upload request", "includeAllFiles must be a boolean", "skipUnready must be a boolean", "missing segments",
  "upload already running",
  "job not found", "missing job id", "upload canceled", "upload task canceled before completion", "rlog not found",
})
_UPLOAD_SAFE_ERROR_RE = re.compile(r"segment is still recording or incomplete: [0-9A-Za-z_-]{1,64}")
_UPLOAD_JOB_FIELDS = (
  "ok", "id", "job_id", "action", "includeAllFiles", "status", "done", "cancel_requested", "already_done", "progress",
  "revision", "phase", "step_current", "step_total", "phase_current", "phase_total", "bytes_current", "bytes_total",
  "bytes_per_second", "created_at", "updated_at",
)
_UPLOAD_JOB_MESSAGE_RE = re.compile("|".join((
  "", "Preparing upload", r"Prepared \d+/\d+", "Uploading files", r"Uploaded \d+/\d+", "Sending notification",
  "Finalizing upload", "Canceling upload", "Upload canceled",
)))
_UPLOAD_RESULT_FIELDS = ("ok", "canceled", "uploaded", "total", "uploadedAt", "target")
_UPLOAD_RESULT_MESSAGE_RE = re.compile(r"\d+/\d+ uploaded|Canceled \d+/\d+")
_UPLOAD_SEGMENT_FIELDS = ("segment", "route", "segmentIndex", "ok", "totalSize", "totalSizeLabel")
_UPLOAD_FILE_FIELDS = ("kind", "name", "size", "sizeLabel")
_UPLOAD_TEST_FIELDS = ("ok", "target", "session", "status", "elapsed_ms")


def _scalar(value) -> bool:
  return value is None or isinstance(value, (bool, int, float, str))


def _pick(src, fields) -> dict:
  if not isinstance(src, dict):
    return {}
  return {k: src[k] for k in fields if k in src and _scalar(src[k])}


def _upload_error(value, fallback: str):
  if value is None:
    return None
  text = str(value)
  return text if text in _UPLOAD_SAFE_ERRORS or _UPLOAD_SAFE_ERROR_RE.fullmatch(text) else fallback


def _upload_files(files) -> list:
  return [_pick(f, _UPLOAD_FILE_FIELDS) for f in files if isinstance(f, dict)] if isinstance(files, list) else []


def _upload_segment(item) -> dict:
  out = _pick(item, _UPLOAD_SEGMENT_FIELDS)
  out["files"] = _upload_files(item.get("files") if isinstance(item, dict) else None)
  if isinstance(item, dict) and item.get("error") is not None:
    out["error"] = _upload_error(item.get("error"), "upload_failed")
  return out


def _upload_result(result):
  if not isinstance(result, dict):
    return None
  out = _pick(result, _UPLOAD_RESULT_FIELDS)
  results = result.get("results")
  if isinstance(results, list):
    out["results"] = [_upload_segment(item) for item in results if isinstance(item, dict)]
  message = result.get("message")
  if isinstance(message, str) and _UPLOAD_RESULT_MESSAGE_RE.fullmatch(message):
    out["message"] = message
  elif "uploaded" in out and "total" in out:
    out["message"] = f"{out['uploaded']}/{out['total']} uploaded"
  if result.get("error") is not None:
    out["error"] = _upload_error(result.get("error"), "upload_failed")
  return out


def filter_upload_answer(payload: dict) -> dict:
  """Answers of /api/dashcam/upload, /start, /job, /cancel: job progress and per-segment outcome only."""
  out = _pick(payload, _UPLOAD_JOB_FIELDS)
  if "message" in payload:
    message = payload.get("message")
    out["message"] = message if isinstance(message, str) and _UPLOAD_JOB_MESSAGE_RE.fullmatch(message) else ""
  if "error" in payload:
    out["error"] = _upload_error(payload.get("error"), "upload_failed")
  if "result" in payload:
    out["result"] = _upload_result(payload.get("result"))
  if isinstance(payload.get("job"), dict):
    out["job"] = filter_upload_answer(payload["job"])
  # A direct (non-job) upload answers with the result fields at the top level.
  if isinstance(payload.get("results"), list):
    out.update(_upload_result(payload) or {})
  return out


def filter_upload_summary_answer(payload: dict) -> dict:
  out = _pick(payload, ("ok",))
  summaries = payload.get("summaries")
  if isinstance(summaries, list):
    out["summaries"] = [_upload_segment(item) for item in summaries if isinstance(item, dict)]
  if "error" in payload:
    out["error"] = _upload_error(payload.get("error"), "upload_failed")
  return out


def filter_upload_test_answer(payload: dict) -> dict:
  """The upload test reports the saved upload URL and raw connection errors, which may carry credentials; a remote
  page gets the outcome only."""
  out = _pick(payload, _UPLOAD_TEST_FIELDS)
  if "error" in payload:
    out["error"] = _upload_error(payload.get("error"), "upload_test_failed")
  return out


def filter_web_settings(settings):
  if not isinstance(settings, dict):
    return {}
  return {k: v for k, v in settings.items() if not _WEB_SETTINGS_PRIVATE.search(str(k))}


def filter_web_settings_answer(payload: dict) -> dict:
  payload = dict(payload)
  if "settings" in payload:
    payload["settings"] = filter_web_settings(payload.get("settings"))
  return payload


# Catalog settings a remote session writes only up to this value (all start at 0): the higher values start a control
# path remote sessions may not reach. CancelButtonMode 2 makes a long cancel press switch Always Lateral for the drive,
# which a remote session may not write itself. remote_gate refuses the higher values; the snapshot leaves them out of the page.
REMOTE_CATALOG_MAX = {"CancelButtonMode": 1}


def _value_number(value):
  try:
    return float(value)
  except (TypeError, ValueError):
    return None


def _limit_catalog(catalog, values):
  """Offer a remote page only the allowed values. A setting already above its limit (set on the device's own network)
  keeps its full range, so the page still shows the value in effect instead of reading it as a lower one."""
  if not isinstance(catalog, dict) or not isinstance(catalog.get("items_by_group"), dict):
    return catalog
  values = values if isinstance(values, dict) else {}

  def limit(item):
    if not isinstance(item, dict) or item.get("name") not in REMOTE_CATALOG_MAX:
      return item
    cap = REMOTE_CATALOG_MAX[item["name"]]
    current = _value_number(values.get(item["name"], item.get("default", 0)))
    if current is None or current > cap:
      return item
    return dict(item, max=min(item.get("max", cap), cap))

  limited = {group: [limit(item) for item in items] if isinstance(items, list) else items
             for group, items in catalog["items_by_group"].items()}
  return {**catalog, "items_by_group": limited}


def filter_settings_snapshot(payload: dict) -> dict:
  payload = dict(payload)
  if "settings" in payload:
    payload["settings"] = _limit_catalog(payload["settings"], payload.get("values"))
  payload["device_network"] = {}
  payload["device_ssh"] = {}
  payload["profiles"] = []
  values = payload.get("device_values")
  payload["device_values"] = (
    {k: v for k, v in values.items() if k in REMOTE_EXTRA_READ_PARAMS} if isinstance(values, dict) else {}
  )
  return payload


# Status reads the remote page polls (Carrot Vision test, eGPU model, internal model). Their free-form fields (error
# details from model downloads, which can quote a custom manifest URL with credentials; Jetson connection errors and
# addresses; state-file extras, log paths, pids) are left out; states, codes, progress and model names stay.
_CODE_RE = re.compile(r"[A-Za-z0-9_.:-]{1,64}")


def _code(value):
  return value if isinstance(value, str) and _CODE_RE.fullmatch(value) else None


def filter_vision_test_status(payload: dict) -> dict:
  out = _pick(payload, ("ok", "status", "runner_alive", "webrtcd_port_open"))
  children = payload.get("children")
  if isinstance(children, dict):
    out["children"] = {str(k): {"alive": v.get("alive") is True} for k, v in children.items()
                       if isinstance(v, dict) and _CODE_RE.fullmatch(str(k))}
  streams = payload.get("vipc_streams")
  if isinstance(streams, list):
    out["vipc_streams"] = [v for v in streams if type(v) is int]
  out["device"] = _pick(payload.get("device"), ("carrot_vision_enabled", "is_offroad", "is_onroad"))
  if "error" in payload:
    out["error"] = "vision_test_error" if payload.get("error") else ""
  return out


_EGPU_FIELDS = ("ok", "available", "state", "model_id", "sha256", "display_name", "downloaded_bytes", "total_bytes",
                "progress", "retry_count", "retry_in_seconds", "active", "started_at", "updated_at", "compiled",
                "engaged", "can_restart")
_JETLINK_FIELDS = ("label", "state", "severity", "fresh", "active", "temp_c", "model", "sha256")
# The fixed reasons the eGPU card translates (web/src/features/tools/egpu_model.js); other reasons are raw errors.
_JETLINK_REASONS = frozenset({"Host not connected", "Host connection unavailable", "Host health unavailable"})


def filter_egpu_status(payload: dict) -> dict:
  out = _pick(payload, _EGPU_FIELDS)
  if "error_code" in payload:
    out["error_code"] = _code(payload.get("error_code"))
  if "detail" in payload:
    out["detail"] = None
  recovery = payload.get("recovery")
  if isinstance(recovery, dict):
    out["recovery"] = {"state": _code(recovery.get("state"))} if recovery else {}
  if "jetlink" in payload:
    host = payload.get("jetlink")
    out["jetlink"] = _pick(host, _JETLINK_FIELDS) if isinstance(host, dict) else None
    if isinstance(host, dict) and host.get("reason") in _JETLINK_REASONS:
      out["jetlink"]["reason"] = host["reason"]
  if "error" in payload:
    out["error"] = "egpu_status_error" if payload.get("error") else None
  return out


_INTERNAL_MODEL_FIELDS = ("ok", "requested", "phase", "downloaded_bytes", "total_bytes", "progress", "started_at",
                          "updated_at", "active", "in_use", "onroad", "engaged", "live_switch", "can_select")
_INTERNAL_MODEL_ENTRY_FIELDS = ("id", "name", "size", "stock", "recommended", "experimental", "prepared")


def filter_internal_model_status(payload: dict) -> dict:
  out = _pick(payload, _INTERNAL_MODEL_FIELDS)
  models = payload.get("models")
  if isinstance(models, list):
    out["models"] = [_pick(m, _INTERNAL_MODEL_ENTRY_FIELDS) for m in models if isinstance(m, dict)]
  for key in ("error_code", "fallback_reason"):
    if key in payload:
      out[key] = _code(payload.get(key))
  if "detail" in payload:
    out["detail"] = None
  if "error" in payload:
    out["error"] = "internal_model_status_error" if payload.get("error") else None
  return out
