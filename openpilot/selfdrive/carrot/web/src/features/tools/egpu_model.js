"use strict";
import { modelText } from "./internal_model.js";
import { externalModels, ownEgpu, renderModelTabs } from "./model_library.js";

// Tools card: the driving model of an eGPU, or of a phone or a Mac on the comma's USB port.
// Server: /api/egpu/model (features/egpu_model.py). A Jetson has its own card (js/pages/jetson.js).

const POLL_INTERVAL_MS = 2000;
let pollTimer = null;
let lastStatus = null;
let restartPending = false;
let picked = "";  // Chosen in the list but not applied yet
let applying = false;

const FALLBACK_STRINGS = {
  recovering: "Reconnecting",
  recovering_detail: "The internal model remains in use while eGPU recovery is attempted, up to three times.",
  recovery_ready: "Ready · waiting to switch",
  recovery_ready_detail: "Test calculations passed. The internal model remains in use until the vehicle stops or you intervene with steering.",
  recovery_stopped: "Recovery stopped",
  recovery_stopped_detail: "The internal model remains in use. Once parked, restart the comma. Recovery stopped because a check failed or the retry limit was reached.",
  title: "eGPU driving model",
  checking: "Checking model",
  downloading: "Downloading",
  verifying: "Verifying download",
  ready: "Ready to compile",
  waiting_for_ignition: "Waiting for ignition",
  compiling: "Compiling",
  compiled: "Ready",
  error: "Setup failed",
  runtime_error: "Stopped",
  recovery_restart: "Once parked, press Reboot below once. If this happens again, send a screenshot of this card for support.",
  waiting_for_network: "Waiting for network / automatic retry",
  installing: "Installing eGPU package",
  installed: "Installed · next start",
  not_connected: "Not connected",
  not_connected_detail: "No eGPU is connected. The internal model drives.",
  after_reboot: "Applies after a reboot",
  after_reboot_detail: "{name} is used until then. Once parked, turn the ignition off and reboot comma. A model that is new here needs internet access.",
  confirm: "Switch the eGPU model to {name}? It applies after the next reboot. A model that is new here is downloaded first and needs internet access.",
  noo: "Takes the navigation route",
  no_noo: "No navigation route",
  first_download: "{size} download the first time",
  active: "In use",
  waiting_for_network_detail: "Keep an internet connection available. Installation retries automatically every 30 seconds.",
  installing_detail: "Preparing the verified model and runtime. The current driving model continues running.",
  installed_detail: "Installation is complete. The eGPU will be tried at the next ignition session; no restart is needed while driving.",
  failure_dns: "Cannot resolve the download server address. Check the internet connection; retry is automatic.",
  failure_clock: "Certificate not yet valid. Waiting for the device clock/network to recover; retry is automatic.",
  failure_network: "Download connection interrupted. Retrying automatically.",
  failure_server: "The download server is temporarily unavailable. Retrying automatically.",
  failure_certificate: "Server certificate verification failed. The download was stopped; verification remains enabled.",
  failure_download: "The server refused the download or the requested file is unavailable.",
  failure_storage: "Not enough free storage to install the eGPU package.",
  failure_install: "The eGPU package could not be installed or verified. The saved diagnostic report contains the cause.",
  failure_rejected: "A previous failure blocked this model. Compiling again does not resolve a runtime failure. If it remains after a reboot, download the diagnostics and send them for support.",
  diagnostics: "Download diagnostics",
  retry_verification: "Check again at the next reboot",
  retry_confirm: "Repeat the file check and the test inference at the next comma reboot? The eGPU is not started now, and the diagnostic report stays.",
  retry_pending: "The check is scheduled. Reboot comma once while parked.",
  retry_offroad: "It can be scheduled with the ignition off.",
  blocked_device: "The eGPU hung or did not answer, so it is not used for now. Once parked, reboot comma and it is checked and used again. If it hangs again, check the eGPU's power and USB connection.",
  blocked_verify: "This model is not used because it failed a check. You can schedule one more check for the next reboot.",
  blocked_missing: "This model is blocked, but its diagnostic record is missing or does not match. Send the diagnostic report for support.",
  failure_runtime: "The eGPU could not start or continue running. The internal model is selected.",
  failure_pcie: "The eGPU connection could not start. The internal model is selected.",
  failure_timeout: "The eGPU took too long to respond. The internal model is selected.",
  failure_usb: "Communication with the eGPU was interrupted. The internal model is selected.",
  checking_detail: "Checking the model catalog. You can keep using openpilot.",
  downloading_detail: "Download may continue while driving. Do not restart or power off until it finishes.",
  verifying_detail: "Checking the complete file. This can take a moment.",
  ready_detail: "Park, turn ignition on, then restart once to compile.",
  waiting_for_ignition_detail: "Keep the car parked and ignition on, then restart to compile.",
  compiling_detail: "Keep the car parked and ignition on. The screen will update when compilation finishes.",
  error_detail: "The eGPU is not ready. Send a screenshot of this card for support.",
  restart: "Restart & compile",
  restart_confirm: "Park the car and turn ignition on. Restart now to compile the eGPU big model?",
  restart_requested: "Restart requested. Compilation will begin during boot.",
  host_usb_error: "Comma USB setup blocked",
  handoff_opt_in_missing: "USB ADB handoff permission is missing.",
  handoff_opt_in_invalid: "USB ADB permission marker ownership, permissions or file type failed validation.",
  handoff_controller: "The USB controller is unsupported.",
  handoff_platform: "The required comma platform marker is missing.",
  handoff_offroad: "Turn ignition off and wait for comma to enter offroad.",
  handoff_usb_role: "Comma USB has not entered device role (ufp).",
  handoff_gadget_identity: "The g1 USB identity differs from the expected ADB gadget.",
  handoff_gadget_functions: "The g1 functions differ from the expected ADB and network configuration.",
  handoff_gadget_tree: "USB gadget entry count or file type validation failed.",
  handoff_controller_changed: "The g1 USB controller binding changed during validation.",
  handoff_other_owner: "Another USB gadget has a bound controller.",
  handoff_lock_invalid: "USB handoff lock ownership or file type is invalid.",
  handoff_lock_busy: "Another USB handoff is in progress.",
  handoff_udc_attribute: "The g1 controller attribute has an invalid file type.",
  handoff_write_failed: "The USB controller unbind write was incomplete.",
  handoff_still_bound: "The g1 gadget remains bound after the unbind request.",
  handoff_io_error: "USB handoff file access failed. See the stage and error number below.",
  handoff_not_root: "The USB handoff helper requires root privileges.",
  handoff_helper_failed: "The USB handoff helper exited without a reason.",
  host_ok: "Connected",
  host_warning: "High temperature",
  host_error: "Host error / connection lost",
  host_off: "Jetson has not started",
  host_off_detail: "The cable has power, but the Jetson did not start. Its boot firmware (QSPI) may be missing or too old, or it cannot read the SSD. If the SSD is new in this Jetson, it may be updating that firmware: leave the power on and wait about 15 minutes. If that does not help, plug the SSD into the comma and open Make a Jetson SSD to see what the Jetson left on it.",
  host_silent: "Jetson does not answer",
  host_silent_detail: "The USB connection is there, but nothing answers. The Jetson may have stopped while starting, also because of an old boot firmware (QSPI). If the SSD is new in this Jetson, it may be updating that firmware: leave the power on and wait about 15 minutes. If that does not help, turn the Jetson off and on, or plug the SSD into the comma and open Make a Jetson SSD.",
  host_unknown: "Waiting for current host health",
  host_ip: "Host IP",
  host_no_ip: "Unavailable",
  host_not_connected: "Host not connected",
  host_unavailable: "Host connection unavailable",
  host_health_unavailable: "Host health unavailable",
};

function t(key, values = {}) {
  const fallback = FALLBACK_STRINGS[key] || key;
  const text = typeof getUIText === "function" ? getUIText(`egpu_model_${key}`, fallback) : fallback;
  return text.replace(/\{(\w+)\}/g, (_match, name) => values[name] ?? "");
}

function hostReason(reason) {
  const code = String(reason || "").match(/\[adb-handoff:([a-z_]+)\]/)?.[1];
  const key = `handoff_${code}`;
  if (code && FALLBACK_STRINGS[key]) return t(key);
  return ({
    "Host not connected": t("host_not_connected"),
    "Host connection unavailable": t("host_unavailable"),
    "Host health unavailable": t("host_health_unavailable"),
  })[reason] || reason;
}

function formatBytes(value) {
  const bytes = Math.max(0, Number(value) || 0);
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(0)} KB`;
  return `${(bytes / (1024 * 1024)).toFixed(bytes >= 1024 * 1024 * 1024 ? 0 : 1)} MB`;
}

function elapsedText(startedAt) {
  const elapsed = Math.max(0, Math.floor(Date.now() / 1000 - (Number(startedAt) || Date.now() / 1000)));
  const minutes = Math.floor(elapsed / 60);
  return `${String(minutes).padStart(2, "0")}:${String(elapsed % 60).padStart(2, "0")}`;
}

function modelDisplayName(status) {
  const explicitName = String(status?.display_name || "").trim();
  if (explicitName) return explicitName;

  const modelId = String(status?.model_id || "").toLowerCase();
  if (modelId.includes("light-speed-2")) return "Light speed 2";
  if (modelId.includes("light-speed")) return "Light speed";
  if (modelId.includes("flip-flop")) return "Flip Flop";
  if (modelId.includes("md-v3")) return "MD v3";
  if (modelId.includes("nav-n16")) return "N16 Nav (NOO)";
  if (modelId.includes("comma-nav-")) return "Nav Model (cf8f6120)";
  if (modelId.includes("pr39047") || modelId.includes("mdm-v1") || modelId.includes("6f4c0faf-256f2178") || modelId.includes("4bfb5340-e20cde17")) return "Mountain Dew";
  if (modelId.includes("pr38932") || modelId.includes("cinque-v3")) return "Cinque v3";
  if (modelId.includes("pr38823") || modelId.includes("cinque-v2")) return "Cinque v2";
  if (modelId.includes("pr38771") || modelId.includes("cinque-terre")) return "Cinque Terre";
  if (modelId.includes("bmrlanpv6")) return "BMRLNAP v6";
  if (modelId.includes("pr38739") || modelId.includes("tgc")) return "TGC";
  if (modelId.includes("pr38726") || modelId.includes("time-to-go")) return "Time to Go";
  return "";
}

function libraryRow(library, id) {
  return (library?.models || []).find((model) => model.id === id) || null;
}

function modelNote(row, before = false) {
  if (!row) return "";
  const download = before && !row.egpu_bytes && row.download_bytes ? t("first_download", { size: formatBytes(row.download_bytes) }) : "";
  return [t(row.noo ? "noo" : "no_noo"), download].filter(Boolean).join(" · ");
}

/* A phone or a Mac: it brings its own model, so there is nothing to choose. */
function describeHost(host) {
  const severity = ["ok", "warning", "error", "unknown"].includes(host.severity) ? host.severity : "unknown";
  const blocked = String(host.reason || "").includes("[adb-handoff:");
  const why = ["off", "silent"].includes(host.unanswered) ? host.unanswered : "";
  const temperature = Number.isFinite(host.temp_c) ? `${host.temp_c.toFixed(1)} °C` : "";
  const state = blocked ? t("host_usb_error") : why ? t(`host_${why}`) : severity === "ok" && host.active ? t("active") : t(`host_${severity}`);
  const help = why && !blocked ? t(`host_${why}_detail`) : "";  // Several sentences: small, like the other advice on this card
  const reason = help ? "" : hostReason(host.reason) || "";
  return {
    name: (host.fresh === true && typeof host.model === "string" && host.model.trim()) || t("checking"),
    tone: severity === "error" || why ? "error" : "", state: [state, temperature].filter(Boolean).join(" · "), detail: reason, note: help,
    amount: [help || (reason && reason !== host.reason) ? host.reason : "", host.addresses?.length ? `${t("host_ip")} ${host.addresses.join(", ")}` : ""].filter(Boolean).join(" · "),
  };
}

/* What the card says about the eGPU. The headline is the chosen model, as on the card of the built-in models. */
function describeEgpu(status, choice = "") {
  const library = status.library;
  const selected = libraryRow(library, library?.selected);
  const view = { name: selected?.name || modelDisplayName(status) || t("title"), tone: "", detail: "", note: "", percent: null, amount: modelNote(selected),
    reboot: false, retry: false, compile: false, diagnostics: false };
  const chosen = libraryRow(library, choice);
  if (chosen) return { ...view, state: modelText("pending", { name: chosen.name }), amount: modelNote(chosen, true), apply: true };

  const state = String(status.state || "checking");
  const failed = state === "error" && !status.active;
  const runtimeFailure = failed && ["runtime", "pcie", "timeout", "usb"].includes(status.error_code);
  const rejection = status.rejection || {};
  const blocked = Boolean(rejection.blocked) && !status.active;
  if (library?.reboot_required && !failed) {
    return { ...view, state: t("after_reboot"), reboot: true,
      detail: t("after_reboot_detail", { name: libraryRow(library, library.effective)?.name || library.effective_name || modelDisplayName(status) }) };
  }
  if (status.active) return { ...view, state: t("active") };
  if (["compiled", "installed"].includes(state) && status.egpu_connected === false) {
    return { ...view, state: t("not_connected"), detail: t("not_connected_detail") };
  }
  view.state = t(runtimeFailure ? "runtime_error" : state);
  if (failed || state === "recovery_stopped") view.tone = "error";
  if (["checking", "downloading", "verifying", "compiling", "waiting_for_network", "installing"].includes(state)) view.tone = "running";
  // Raw worker stages and exception messages remain in the API and saved logs.
  // The card explains the next user action, including a safe fallback for new error codes.
  const failureKey = `failure_${status.error_code}`;
  if (status.error_code) view.detail = t(Object.hasOwn(FALLBACK_STRINGS, failureKey) ? failureKey : "error_detail");
  else if (state !== "compiled") view.detail = t(`${state}_detail`);
  if (runtimeFailure) view.note = t("recovery_restart");
  if (blocked) {
    view.detail = t(rejection.reason === "device_restart_required" ? "blocked_device"
      : rejection.reason === "diagnostics_missing" ? "blocked_missing" : "blocked_verify");
    // After a hang the next reboot checks by itself. A failed check is only repeated when it is asked for.
    view.retry = rejection.reason === "verification_required";
    view.note = [!view.retry ? "" : rejection.retry_pending ? t("retry_pending") : rejection.can_request ? "" : t("retry_offroad"),
      rejection.error ? `${rejection.phase || ""}: ${rejection.error}` : ""].filter(Boolean).join(" · ");
  }
  view.reboot = runtimeFailure || state === "recovery_stopped" || (blocked && (rejection.reason === "device_restart_required" || Boolean(rejection.retry_pending)));
  view.compile = !view.reboot && ["ready", "waiting_for_ignition", "error"].includes(state) && !status.compiled && status.error_code !== "rejected";
  view.diagnostics = failed;

  const percent = Number(status.progress);
  if (state === "downloading" && Number.isFinite(percent)) {
    view.percent = Math.min(100, Math.max(0, percent));
    view.amount = `${formatBytes(status.downloaded_bytes)} / ${formatBytes(status.total_bytes)} · ${percent.toFixed(1)}%`;
  } else if (state === "compiling") {
    view.amount = elapsedText(status.started_at);
  }
  return view;
}

function render(status = lastStatus) {
  lastStatus = status;
  renderCard(status);
  renderModelTabs(status);
}

function fill(id, text) {
  const element = document.getElementById(id);
  element.textContent = text || "";
  element.hidden = !text;
}

function renderCard(status) {
  const card = document.getElementById("egpuModelCard");
  if (!card || !externalModels(status).egpu.shown) return;
  const library = status.library;
  const own = ownEgpu(status);
  if (!libraryRow(library, picked) || picked === library.selected) picked = "";
  const view = own ? describeEgpu(status, picked) : describeHost(status.jetlink);
  card.dataset.state = view.tone || "compiled";
  card.classList.toggle("is-running", view.tone === "running");
  document.getElementById("egpuModelName").textContent = view.name;
  document.getElementById("egpuModelState").textContent = view.state;
  fill("egpuModelDetail", view.detail);
  fill("egpuModelRecovery", view.note);
  fill("egpuModelAmount", view.amount);
  document.getElementById("egpuModelProgress").hidden = view.percent == null;
  document.getElementById("egpuModelProgressBar").style.width = `${view.percent || 0}%`;

  const change = document.getElementById("egpuModelChange");
  const select = document.getElementById("egpuModelSelect");
  change.hidden = !own || !library?.models?.length;
  document.getElementById("egpuModelChangeLabel").textContent = modelText("change");
  select.disabled = applying;
  if (!change.hidden && document.activeElement !== select) {
    const signature = JSON.stringify([library.models.map((model) => [model.id, model.name, model.noo]), t("noo")]);
    if (select.dataset.signature !== signature) {
      select.dataset.signature = signature;
      select.replaceChildren(...library.models.map((model) => {
        const option = document.createElement("option");
        option.value = model.id;
        option.textContent = `${model.name} · ${t(model.noo ? "noo" : "no_noo")}`;
        return option;
      }));
    }
    select.value = picked || library.selected;
  }

  const button = (id, label, shown, enabled = true) => {
    const element = document.getElementById(id);
    element.textContent = label;
    element.hidden = !shown;
    element.disabled = !enabled;
  };
  button("btnEgpuModelApply", modelText("apply"), view.apply, !applying);
  button("btnEgpuModelReboot", typeof getUIText === "function" ? getUIText("reboot", "Reboot") : "Reboot", view.reboot, !status.engaged);
  button("btnEgpuCompileRestart", restartPending ? t("checking") : t("restart"), view.compile, !restartPending && status.can_restart === true);
  button("btnEgpuRetryVerification", t("retry_verification"), view.retry, Boolean(status.rejection?.can_request) && !status.rejection?.retry_pending);
  button("egpuModelDiagnostics", t("diagnostics"), view.diagnostics);
}

async function refresh() {
  try {
    render(await getJson("/api/egpu/model"));
  } catch (_error) {
    // Keep the cards, but no temperature or address that may be old by now.
    if (lastStatus) render({ ...lastStatus, jetlink: lastStatus.jetlink && {
      ...lastStatus.jetlink, severity: "unknown", addresses: [], temp_c: null, reason: "", fresh: false, unanswered: null,
    } });
  } finally {
    window.clearTimeout(pollTimer);
    pollTimer = window.setTimeout(refresh, POLL_INTERVAL_MS);
  }
}

async function applyModel() {
  const row = libraryRow(lastStatus?.library, picked);
  if (!row || applying) return;
  if (!await appConfirm(t("confirm", { name: row.name }), { title: t("title"), confirmLabel: modelText("change") })) return;
  applying = true;
  render();
  try {
    const result = await postJson("/api/egpu/model/library", { action: "select", model: row.id });
    picked = "";
    lastStatus = { ...lastStatus, library: result.library };
  } catch (error) {
    if (typeof showAppToast === "function") showAppToast(error?.message || String(error), { tone: "error" });
  } finally {
    applying = false;
    render();
    await refresh();
  }
}

async function requestCompileRestart() {
  if (!await appConfirm(t("restart_confirm"), { title: t("restart") })) return;
  const button = document.getElementById("btnEgpuCompileRestart");
  restartPending = true;
  if (button) {
    button.disabled = true;
    button.textContent = t("checking");
  }
  try {
    await postJson("/api/egpu/model/compile-restart", {});
    if (typeof showAppToast === "function") showAppToast(t("restart_requested"));
    return;
  } catch (error) {
    restartPending = false;
    if (typeof showAppToast === "function") {
      showAppToast(`${t("error")}: ${error?.message || error}`, { tone: "error", duration: 5000 });
    }
    if (typeof showError === "function") showError("eGPU model", error);
    await refresh();
  }
}

async function requestVerification() {
  const sha256 = lastStatus?.sha256;
  if (!await appConfirm(t("retry_confirm"), { title: t("retry_verification") })) return;
  const button = document.getElementById("btnEgpuRetryVerification");
  if (button) button.disabled = true;
  try {
    await postJson("/api/egpu/model/retry-verification", { sha256 });
    if (typeof showAppToast === "function") showAppToast(t("retry_pending"));
  } catch (error) {
    if (typeof showAppToast === "function") showAppToast(`${t("error")}: ${error?.message || error}`, { tone: "error" });
  }
  await refresh();
}

function init() {
  const bind = (id, name, handler) => {
    const element = document.getElementById(id);
    if (!element || element.dataset.bound === "1") return;
    element.dataset.bound = "1";
    element.addEventListener(name, handler);
  };
  bind("btnEgpuCompileRestart", "click", requestCompileRestart);
  bind("btnEgpuRetryVerification", "click", requestVerification);
  bind("btnEgpuModelApply", "click", applyModel);
  // The reboot row further down asks first, and shows how it goes.
  bind("btnEgpuModelReboot", "click", () => document.getElementById("btnReboot")?.click());
  bind("egpuModelSelect", "change", (event) => {
    picked = event.target.value;
    event.target.blur();
    render();
  });
  if (!pollTimer) refresh();
}

const CarrotEgpuModel = Object.freeze({ init, refresh, render });
globalThis.CarrotEgpuModel = CarrotEgpuModel;

export { CarrotEgpuModel, describeEgpu, describeHost, modelDisplayName };
