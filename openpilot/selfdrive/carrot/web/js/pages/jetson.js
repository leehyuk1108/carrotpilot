"use strict";

// The Jetson's tab of the driving model card, and "Jetson connection" under Tools › Jetson.
// Server: /api/jetson, and /api/remote_support for the actions (features/remote_support.py).
let jetsonPanelState = null;   // The last answer of /api/jetson
let jetsonPanelError = "";
let jetsonPanelTimer = null;
let jetsonPanelLoading = false;
let jetsonLinkStatus = null;   // The last answer of /api/egpu/model, which Tools asks for anyway
let jetsonLinkOpen = false;
let jetsonPicked = "";         // Chosen in the list but not applied yet
let jetsonChoiceBusy = false;
let jetsonChoiceRevision = 0;
let jetsonAskedAt = 0;         // When a model was applied here last

const JETSON_WAKES_MS = 20000;  // A sleeping Jetson that was asked for a model is on its way
const JETSON_STAGES = ["mirror", "download", "verify", "upload", "patch", "parse", "build", "load", "warmup"];
const JETSON_FAILURES = [...JETSON_STAGES, "space", "disk", "memory"];
const JETSON_WAITS = ["check", "offline", "pause", "login", "server", "later"];   // The comma's builder between its steps

/* Models that are made ready before they are chosen, on this card and on that of the built-in models.
   rows: { key, name, state, tone, retry }; act(key, wanted) keeps a failed one or drops one. */
function renderModelsAhead(id, rows, act) {
  const list = document.getElementById(id);
  const signature = JSON.stringify([rows, getUIText("models_ahead_drop")]);
  list.hidden = !rows.length;
  if (list.dataset.signature === signature) return;
  list.dataset.signature = signature;
  list.replaceChildren(...rows.map((row) => {
    const item = document.createElement("li");
    const words = document.createElement("div");
    const name = document.createElement("b");
    const state = document.createElement("span");
    name.textContent = row.name;
    state.textContent = row.state;
    words.append(name, state);
    item.className = row.tone ? `is-${row.tone}` : "";
    item.append(words, ...(row.retry ? [true, false] : [false]).map((wanted) => {
      const button = document.createElement("button");
      button.type = "button";
      button.className = "btn egpu-model-card__action";
      button.textContent = getUIText(wanted ? "models_ahead_retry" : "models_ahead_drop");
      button.onclick = () => act(row.key, wanted);
      return button;
    }));
    return item;
  }));
}

function jetsonModelText(key, vars = null) {
  return getUIText(`jetson_model_${key}`, "", vars);
}

function jetsonLinkText(key, vars = null) {
  return getUIText(`jetson_link_${key}`, "", vars);
}

function jetsonName(selection, sha) {
  return (selection?.models || []).find((m) => m.sha === sha)?.name || "";
}

function jetsonSourceGone(selection, model) {
  return Boolean(model?.unavailable) && !(selection.cached || []).includes(model.sha);
}

/* One line about a model: what it takes, how big it is, and before it is chosen, how it gets to the Jetson. */
function jetsonModelNote(selection, sha, before = false) {
  const row = (selection.models || []).find((m) => m.sha === sha);
  if (!row) return "";
  const size = jetsonModelText("size", { size: (row.size / 1e6).toFixed(0) });
  const delivery = !before ? "" : jetsonModelText((selection.cached || []).includes(sha) ? "at_once" : jetsonSourceGone(selection, row) ? "gone" : "first_download");
  return [jetsonModelText(row.nav ? "nav" : "no_nav"), size, delivery].filter(Boolean).join(" · ");
}

/* What the card says. The headline is the chosen model, as on the card of the built-in models. */
function describeJetson(value, picked = "") {
  const text = jetsonModelText;
  const link = value?.jetlink || {};
  const health = link.health || {};
  const s = value?.selection || { models: [] };
  const asked = s.pending || s.failed || s.approved || "";
  const view = { name: jetsonName(s, asked) || link.model || getUIText("tools_section_jetson", "Jetson"), state: "", tone: "", detail: "", fraction: null,
    amount: jetsonModelNote(s, asked), apply: "", ahead: "", wakeUp: "", cancel: "" };
  if (link.state === "updating") {
    const { state, fraction } = link.update || {};
    const known = ["waiting_internet", "downloading", "verifying", "failed"].includes(state) ? state : "checking";
    const percent = state === "downloading" && Number.isFinite(fraction) ? ` ${Math.floor(fraction * 100)}%` : "";
    return { ...view, state: text(`update_${known}`) + percent, tone: state === "failed" ? "error" : "running", fraction: state === "downloading" ? fraction : null,
      detail: text(state === "failed" ? "update_failed_detail" : "update_detail"), amount: "" };
  }
  const asleep = Boolean(value?.nap?.asleep);  // What is asked for wakes it. What failed before it slept again is still told.
  // It wakes within seconds, but not again for a model that got nowhere for an hour.
  const waking = asleep && Boolean(s.pending) && Date.now() - jetsonAskedAt < JETSON_WAKES_MS;
  if (asleep && !(s.compatible && (picked || s.pending || s.failed))) {
    return { ...view, state: text("asleep"), detail: text("asleep_detail"), amount: "", apply: text("wake"), wake: true };
  }
  if (!asleep && (!link.fresh || !["loading", "ready"].includes(link.state))) {
    const why = link.fresh && ["off", "silent"].includes(link.unanswered) ? link.unanswered : "";
    if (why) return { ...view, state: text(`lost_${why}`), tone: "error", detail: text(`lost_${why}_detail`), amount: "" };
    if (link.fresh && link.state === "connecting") return { ...view, state: text("connecting"), tone: "running" };
    return { ...view, state: text("lost"), tone: "error", detail: text("lost_detail"), amount: (link.fresh && link.detail) || "" };
  }

  const temperature = health.fresh && Number.isFinite(health.temp_c) ? `${health.temp_c.toFixed(1)} °C` : "";
  const active = s.compatible ? Boolean(s.active) : Boolean(link.active);
  if (!s.compatible) {
    // An older Jetson brings its own model.
    Object.assign(view, { name: link.model || view.name, state: text(active ? "active" : "connected"), detail: text("old"), amount: "" });
  } else if (picked) {
    return { ...view, state: getUIText("internal_model_pending", "", { name: jetsonName(s, picked) }), amount: jetsonModelNote(s, picked, true),
      apply: getUIText("internal_model_apply"), detail: asleep ? text("asleep_work") : "",
      ahead: (s.cached || []).includes(picked) || (s.ahead || []).some((m) => m.sha === picked && !m.failed) ? "" : getUIText("models_ahead_add") };
  } else if (JETSON_STAGES.includes(s.stage)) {
    const percent = Number.isFinite(s.fraction) ? ` ${Math.round(s.fraction * 100)}%` : "";
    Object.assign(view, { name: jetsonName(s, asked || s.loaded) || view.name, state: text(`stage_${s.stage}`) + percent, tone: "running",
      fraction: Number.isFinite(s.fraction) ? s.fraction : null, detail: text("keep_power"), cancel: s.pending ? text("cancel") : "" });
  } else if (s.failed) {
    const gone = jetsonSourceGone(s, s.models.find((m) => m.sha === s.failed));
    const now = jetsonName(s, s.active || s.ready);
    Object.assign(view, { state: text("failed"), tone: "error", cancel: text("forget"), apply: gone ? "" : text("retry"),
      detail: [gone ? text("failed_gone") : text("failed_detail", { stage: text(`step_${JETSON_FAILURES.includes(s.failure) ? s.failure : "connect"}`) }),
        now && now !== view.name ? text("now", { name: now }) : ""].filter(Boolean).join(" ") });
  } else if (s.pending && s.work?.sha === s.pending) {
    // Made ready beside the present model, which goes on driving.
    const now = jetsonName(s, s.active || s.ready);
    Object.assign(view, { ...jetsonWork(s.work), tone: "running", cancel: text("cancel"), detail: now ? text("meanwhile", { name: now }) : text("keep_power") });
  } else if (s.pending && asleep) {
    Object.assign(view, { state: text(waking ? "waking" : "asleep"), tone: waking ? "running" : "", detail: text("asleep_work"), cancel: text("cancel") });
  } else if (s.pending) {
    // One that is on the Jetson already does not wait for park.
    const how = (s.cached || []).includes(s.pending) ? "queued_here" : "queued";
    Object.assign(view, { state: text(how), detail: text(`${how}_detail`), cancel: text("cancel") });
  } else if (!s.approved && !s.ready) {
    const resident = jetsonName(s, s.loaded);
    Object.assign(view, { name: text("none"), state: text("connected"), detail: resident ? text("choose_loaded", { name: resident }) : text("choose") });
  } else if (active) {
    Object.assign(view, { name: jetsonName(s, s.active), state: Number.isFinite(s.gpu_ms) ? text("active_gpu", { ms: s.gpu_ms.toFixed(1) }) : text("active"),
      amount: jetsonModelNote(s, s.active) });
  } else if (s.ready) {
    Object.assign(view, { name: jetsonName(s, s.ready), state: text("ready"), amount: jetsonModelNote(s, s.ready) });
  } else {
    Object.assign(view, { state: text("preparing"), tone: "running" });
  }

  if (asleep && !waking) view.wakeUp = text("wake");
  if (temperature && ["warning", "error"].includes(health.severity)) {
    view.state += ` · ${temperature}`;
    view.tone ||= health.severity === "error" ? "error" : "warning";
    view.detail ||= text("hot");
  } else if (link.style === "error" && !s.failed) {
    Object.assign(view, { state: text("fault"), tone: "error", detail: text("fault_detail"), amount: link.detail || "" });
  } else if (link.state === "ready" && !temperature) {
    view.state += ` · ${text("no_temperature")}`;
  }
  if (value.road_map_missing && !view.detail && s.models.find((m) => m.sha === (s.active || s.ready || s.approved))?.nav) view.detail = text("road_map");
  return view;
}

function jetsonWork(work) {
  const fraction = Number.isFinite(work.fraction) ? work.fraction : null;
  const known = JETSON_STAGES.includes(work.stage) || JETSON_WAITS.includes(work.stage) ? work.stage : "check";
  return { fraction, state: jetsonModelText(`stage_${known}`) + (fraction == null ? "" : ` ${Math.round(fraction * 100)}%`) };
}

/* What was asked for ahead of time and is not on the Jetson yet. */
function jetsonAheadRows(s) {
  return (s?.ahead || []).filter((row) => row.sha !== s.pending).map((row) => {
    const line = { key: row.sha, name: jetsonName(s, row.sha), retry: Boolean(row.failed) };
    if (row.failed) {
      return { ...line, tone: "failed", state: getUIText("models_ahead_failed", "", { stage: jetsonModelText(`step_${JETSON_FAILURES.includes(row.failed) ? row.failed : "connect"}`) }) };
    }
    if (s.work?.sha === row.sha) return { ...line, tone: "running", state: jetsonWork(s.work).state };
    return { ...line, tone: "", state: jetsonModelText(row.here ? "ahead_here" : "ahead_queued") };
  });
}

/* The update that is started under Tools › Jetson. The link is down for most of it. */
function jetsonUpdating() {
  return typeof jetsonSetup === "object" && jetsonSetup.value?.update?.state === "running";
}

function jetsonModelTabOpen() {
  return document.getElementById("jetsonModelPanel")?.hidden === false;
}

function jetsonPanelActive() {
  return CURRENT_PAGE === "tools" && !document.hidden && (jetsonModelTabOpen() || jetsonLinkOpen);
}

// Called with every Tools status poll and by the tabs. An unapplied choice stays across refreshes.
function syncJetsonPanel(visible, status) {
  jetsonLinkStatus = status || null;
  renderJetsonLink();
  if (!jetsonPanelActive()) {
    clearTimeout(jetsonPanelTimer);
    jetsonPanelTimer = null;
    return;
  }
  if (visible) renderJetsonModel();
  if (!jetsonPanelLoading && !jetsonPanelTimer) refreshJetsonPanel();
}

function jetsonFill(id, words) {
  const element = document.getElementById(id);
  element.textContent = words || "";
  element.hidden = !words;
}

function renderJetsonModel() {
  if (!jetsonModelTabOpen()) return;
  const value = jetsonPanelState;
  const s = value?.selection || { models: [] };
  const row = s.models.find((m) => m.sha === jetsonPicked);
  const asked = s.pending || s.failed || s.approved || "";
  if (!row || jetsonSourceGone(s, row) || (jetsonPicked === asked && !jetsonChoiceBusy)) jetsonPicked = "";
  let view;
  if (value && !jetsonPanelError) {
    view = describeJetson(value, jetsonPicked);
  } else {
    // The names also come with the Tools status, which pages opened from elsewhere may see.
    const names = jetsonLinkStatus?.jetson || {};
    view = { name: names.active || names.pending || names.ready || names.loaded || jetsonLinkStatus?.jetlink?.model || getUIText("tools_section_jetson", "Jetson"),
      state: jetsonModelText(jetsonPanelError ? "unread" : "checking"), tone: "", detail: jetsonPanelError, amount: "", apply: "", ahead: "", cancel: "", fraction: null };
  }
  if (jetsonUpdating()) {
    view = { ...view, state: jetsonModelText("updating"), tone: "running", detail: jetsonModelText("update_detail"), amount: "", apply: "", ahead: "", cancel: "", fraction: null };
  }
  const card = document.getElementById("jetsonModelCard");
  card.dataset.state = view.tone || "compiled";
  card.classList.toggle("is-running", view.tone === "running");
  document.getElementById("jetsonModelName").textContent = view.name;
  document.getElementById("jetsonModelState").textContent = view.state;
  jetsonFill("jetsonModelDetail", view.detail);
  jetsonFill("jetsonModelAmount", view.amount);
  document.getElementById("jetsonModelProgress").hidden = view.fraction == null;
  document.getElementById("jetsonModelProgressBar").style.width = `${Math.round((view.fraction || 0) * 100)}%`;

  const busy = jetsonChoiceBusy || value?.operation?.state === "running";
  const usable = Boolean(value?.supported && s.compatible) && !jetsonPanelError && !jetsonUpdating();
  document.getElementById("jetsonModelChange").hidden = !usable;
  document.getElementById("jetsonModelChangeLabel").textContent = asked ? getUIText("internal_model_change") : jetsonModelText("pick");
  const select = document.getElementById("jetsonModelSelect");
  select.disabled = busy || !usable;
  if (usable && document.activeElement !== select) fillJetsonModels(select, s, jetsonPicked || asked);
  const apply = document.getElementById("btnJetsonModelApply");
  apply.textContent = view.apply;
  apply.hidden = !view.apply;
  apply.disabled = busy;
  const ahead = document.getElementById("btnJetsonModelAhead");
  ahead.textContent = view.ahead;
  ahead.hidden = !view.ahead;
  ahead.disabled = busy;
  const wake = document.getElementById("btnJetsonModelWake");
  wake.textContent = view.wakeUp;
  wake.hidden = !view.wakeUp;
  wake.disabled = busy;
  renderModelsAhead("jetsonModelsAhead", value?.supported && !jetsonPanelError ? jetsonAheadRows(s) : [], setJetsonAhead);
  const cancel = document.getElementById("btnJetsonModelCancel");
  cancel.textContent = view.cancel;
  cancel.hidden = !view.cancel;
  cancel.disabled = busy;
}

/* Engines already on the Jetson switch in seconds. Others need a download and a build,
   and an upstream file that is gone can only come from the Jetson. */
function fillJetsonModels(select, s, chosen) {
  const cached = new Set(s.cached || []);
  const rows = s.models.map((m) => [m.sha, m.nav, m.name + (cached.has(m.sha) ? ` · ${jetsonModelText("tag_at_once")}`
    : jetsonSourceGone(s, m) ? ` · ${jetsonModelText("tag_gone")}` : ""), jetsonSourceGone(s, m)]);
  const signature = JSON.stringify([rows, jetsonModelText("nav")]);
  if (select.dataset.signature !== signature) {
    select.dataset.signature = signature;
    const first = new Option(jetsonModelText("none"), "");
    first.disabled = true;
    select.replaceChildren(first, ...[true, false].map((nav) => {
      const group = document.createElement("optgroup");
      group.label = jetsonModelText(nav ? "nav" : "no_nav");
      for (const [sha, , label, gone] of rows.filter((row) => row[1] === nav)) {
        const option = new Option(label, sha);
        option.disabled = gone;
        group.append(option);
      }
      return group;
    }));
  }
  select.value = chosen;
}

/* Tools › Jetson › Jetson connection */
function jetsonLinkSummary(status, value) {
  const host = status?.jetlink?.label === "jetSON" ? status.jetlink : null;
  const text = jetsonLinkText;
  if (host?.state === "updating" || jetsonUpdating()) return jetsonModelText("updating");
  if (value?.nap?.asleep || host?.asleep) return jetsonModelText("asleep");
  if (host?.state === "connecting") return text("connecting");
  if (!host || !(status.jetson_connected || host.fresh || host.active)) return text("none");
  return [text("connected"), value?.jetlink?.fresh ? value.jetlink.device : "", Number.isFinite(host.temp_c) ? `${host.temp_c.toFixed(1)} °C` : ""].filter(Boolean).join(" · ");
}

/* Settings › Jetson sleep, and what keeps this Jetson from it. */
function jetsonNapFact(nap) {
  if (!nap?.minutes) return "";
  if (nap.asleep) return jetsonModelText("asleep");
  if (nap.errand) return jetsonLinkText("nap_errand");
  if (!nap.why) return jetsonLinkText("nap_after", { minutes: nap.minutes });
  const known = ["platform", "firmware", "panel", "login", "update", "model", "failed", "stuck"].includes(nap.why) ? nap.why : "other";
  return jetsonLinkText(`nap_${known}`);
}

function jetsonLinkFacts(value) {
  const text = jetsonLinkText;
  const link = value.jetlink || {};
  const health = link.fresh && link.health?.fresh ? link.health : {};
  const here = Boolean(link.fresh && ["loading", "ready"].includes(link.state));
  const transport = { usb: text("usb"), host: text("usb_host") }[link.transport] || String(link.transport || "").toUpperCase();
  const address = value.usb_internet && value.usb_peer ? value.usb_peer : (health.addresses || []).join(", ") || (value.usb?.state === "configured" ? value.usb.peer : "");
  const ssh = value.ssh?.connected ? text("ssh_ok", { name: value.ssh.hostname || value.ssh.transport }) : value.ssh ? text("ssh_failed")
    : text(value.paired ? "ssh_unknown" : "ssh_new");
  return [
    ["fact_link", here ? [transport, link.protocol ? `V${link.protocol}` : ""].filter(Boolean).join(" · ") : text("none")],
    ["fact_device", here && [link.device, link.runtime && `TensorRT ${link.runtime}`].filter(Boolean).join(" · ")],
    ["fact_temperature", here && (Number.isFinite(health.temp_c) ? `${health.temp_c.toFixed(1)} °C` : text("unknown"))],
    ["fact_address", here && address],
    ["fact_internet", here && value.v3_paired && text(value.usb_internet ? "internet_shared" : "unknown")],
    ["fact_nap", jetsonNapFact(value.nap)],
    ["fact_hud", here && text(link.hud_connected === true ? "hud_on" : link.hud_connected === false ? "hud_off" : "unknown")],
    ["fact_ssh", ssh],
  ].filter(([, words]) => words).map(([key, words]) => [text(key), words]);
}

function renderJetsonLink() {
  const row = document.getElementById("btnJetsonLink");
  if (!row || CURRENT_PAGE !== "tools") return;
  const text = jetsonLinkText;
  const value = jetsonPanelState;
  const paired = typeof jetsonSetup === "object" && jetsonSetup.value?.paired;
  const seen = jetsonLinkStatus?.jetlink?.label === "jetSON" && !(jetsonLinkStatus.jetlink.state === "waiting" && jetsonLinkStatus.jetlink.severity === "unknown");
  row.hidden = !(paired || seen || value?.paired);
  if (row.hidden) jetsonLinkOpen = false;
  document.getElementById("jetsonLinkLabel").textContent = text("title");
  document.getElementById("jetsonLinkSub").textContent = jetsonLinkSummary(jetsonLinkStatus, value);
  row.setAttribute("aria-expanded", String(jetsonLinkOpen));
  document.getElementById("jetsonLinkPanel").hidden = !jetsonLinkOpen;
  if (!jetsonLinkOpen) return;

  const busy = value?.operation?.state === "running";
  const facts = document.getElementById("jetsonLinkFacts");
  const rows = value && !jetsonPanelError ? jetsonLinkFacts(value) : [];
  const signature = JSON.stringify(rows);
  if (facts.dataset.signature !== signature) {
    facts.dataset.signature = signature;
    facts.replaceChildren(...rows.map(([name, words]) => {
      const line = document.createElement("div");
      const term = document.createElement("dt");
      const fact = document.createElement("dd");
      term.textContent = name;
      fact.textContent = words;
      line.append(term, fact);
      return line;
    }));
  }
  const operation = value?.operation || {};
  jetsonFill("jetsonLinkNote", jetsonPanelError || (busy && operation.action === "jetson-check" ? text("ssh_checking")
    : operation.state === "error" && String(operation.action || "").startsWith("jetson-") ? operation.error
      : operation.state === "done" && operation.action === "jetson-settings" && operation.result?.usb_restart_required ? text("usb_saved") : ""));
  // Only a Jetson from before V3 needs this.
  document.getElementById("jetsonLinkUsb").hidden = !value || jetsonPanelError !== "" || (value.v3_paired && !value.settings?.usb_management);
  document.getElementById("jetsonLinkUsbLabel").textContent = text("usb_management");
  const usb = document.getElementById("jetsonLinkUsbInput");
  usb.checked = Boolean(value?.settings?.usb_management);
  usb.disabled = busy || !value?.supported;
  const check = document.getElementById("btnJetsonLinkCheck");
  check.textContent = text("ssh_check");
  check.disabled = busy || !value?.paired || jetsonPanelError !== "";
  document.getElementById("btnJetsonLinkHud").textContent = text("hud_settings");
}

function updateJetsonPanel(value) {
  jetsonPanelState = value;
  jetsonPanelError = "";
  if (!jetsonPanelActive()) return;
  renderJetsonModel();
  renderJetsonLink();
}

async function refreshJetsonPanel() {
  clearTimeout(jetsonPanelTimer);
  jetsonPanelTimer = null;
  if (!jetsonPanelActive() || jetsonPanelLoading) return;
  jetsonPanelLoading = true;
  const revision = jetsonChoiceRevision;
  try {
    const value = await getJson("/api/jetson");
    if (revision === jetsonChoiceRevision) updateJetsonPanel(value);
  } catch (error) {
    if (revision === jetsonChoiceRevision) {
      jetsonPanelError = error.message || jetsonModelText("unread");
      if (jetsonPanelActive()) {
        renderJetsonModel();
        renderJetsonLink();
      }
    }
  } finally {
    jetsonPanelLoading = false;
    if (jetsonPanelActive()) jetsonPanelTimer = setTimeout(refreshJetsonPanel, 2000);
  }
}

function postJetson(body) {
  return requestJson("/api/remote_support", {
    method: "POST", headers: { "Content-Type": "application/json", "X-HL-CSRF": jetsonPanelState.csrf },
    body: JSON.stringify({ confirmed: true, ...body }),
  });
}

async function jetsonAction(action, body = {}) {
  try {
    const result = await postJetson({ action, ...body });
    updateJetsonPanel({ ...jetsonPanelState, operation: result.operation });
    await refreshJetsonPanel();
    return true;
  } catch (error) {
    showAppToast(error.message, { tone: "error" });
    renderJetsonLink();
    return false;
  }
}

/* sha: the model to switch to, or null to forget a waiting or a failed one. */
async function submitJetsonChoice(sha) {
  if (jetsonChoiceBusy || jetsonPanelError || !jetsonPanelState?.supported || !jetsonPanelState.selection?.compatible) return;
  const s = jetsonPanelState.selection;
  const row = s.models.find((m) => m.sha === sha);
  if (sha !== null && !row) return;
  const here = (s.cached || []).includes(sha);
  const message = sha === null ? jetsonModelText(s.failed ? "forget_confirm" : "cancel_confirm")
    : [jetsonModelText("confirm", { name: row.name }), jetsonModelText(jetsonPanelState.nap?.asleep ? "asleep_work" : here ? "confirm_when_here" : "confirm_when"),
      jetsonModelText(here ? "confirm_cached" : "confirm_download", { size: (row.size / 1e6).toFixed(0) })].join("\n\n");
  jetsonChoiceBusy = true;
  renderJetsonModel();
  try {
    if (!await appConfirm(message, { title: jetsonModelText("title"),
      confirmLabel: sha === null ? jetsonModelText(s.failed ? "forget_yes" : "cancel") : getUIText("internal_model_change"), cancelLabel: sha === null ? jetsonModelText("keep") : undefined })) return;
    // Polling goes on behind the dialog.
    const now = jetsonPanelState.selection;
    if (sha !== null && (!now?.compatible || jetsonSourceGone(now, now.models.find((m) => m.sha === sha)))) return;
    const result = await postJetson({ action: "jetson-model", sha });
    if (sha !== null) jetsonAskedAt = Date.now();
    jetsonChoiceRevision++;
    jetsonPicked = "";
    updateJetsonPanel({ ...jetsonPanelState, selection: result.selection });
  } catch (error) {
    showAppToast(error.message, { tone: "error" });
  } finally {
    jetsonChoiceBusy = false;
    renderJetsonModel();
  }
}

/* Have a model made ready before it is chosen, or not any more. What drives does not change. */
async function setJetsonAhead(sha, wanted) {
  const row = jetsonPanelState?.selection?.models.find((m) => m.sha === sha);
  if (!row || jetsonChoiceBusy || jetsonPanelError) return;
  jetsonChoiceBusy = true;
  renderJetsonModel();
  try {
    if (wanted && !await appConfirm([jetsonModelText("ahead_confirm", { name: row.name }), jetsonModelText("ahead_confirm_download", { size: (row.size / 1e6).toFixed(0) }),
      jetsonModelText("ahead_confirm_build"), ...(jetsonPanelState.nap?.asleep ? [jetsonModelText("asleep_work")] : [])].join("\n\n"), { title: getUIText("models_ahead_add"), confirmLabel: getUIText("models_ahead_add") })) return;
    const result = await postJetson({ action: "jetson-model-ahead", sha, wanted });
    jetsonChoiceRevision++;
    if (wanted) jetsonPicked = "";
    updateJetsonPanel({ ...jetsonPanelState, selection: result.selection });
  } catch (error) {
    showAppToast(error.message, { tone: "error" });
  } finally {
    jetsonChoiceBusy = false;
    renderJetsonModel();
  }
}

async function setJetsonUsbManagement(input) {
  const wanted = input.checked;
  if (await appConfirm(jetsonLinkText("usb_confirm"), { title: jetsonLinkText("usb_management") })) {
    await jetsonAction("jetson-settings", { settings: { usb_management: wanted } });
  }
  renderJetsonLink();
}

async function openExternalHudSettings() {
  showPage("setting", true);
  await loadSettings();
  await switchSettingTab("carrot");
  await activateSettingGroup("DISP_HUD", true);
}

function bindJetsonPanel() {
  const select = document.getElementById("jetsonModelSelect");
  if (!select) return;
  select.onchange = () => {
    jetsonPicked = select.value;
    select.blur();
    renderJetsonModel();
  };
  document.getElementById("btnJetsonModelApply").onclick = () => (describeJetson(jetsonPanelState, jetsonPicked).wake ? jetsonAction("jetson-wake")
    : submitJetsonChoice(jetsonPicked || jetsonPanelState?.selection?.failed));
  document.getElementById("btnJetsonModelAhead").onclick = () => setJetsonAhead(jetsonPicked, true);
  document.getElementById("btnJetsonModelWake").onclick = () => jetsonAction("jetson-wake");
  document.getElementById("btnJetsonModelCancel").onclick = () => submitJetsonChoice(null);
  document.getElementById("btnJetsonLink").onclick = () => {
    jetsonLinkOpen = !jetsonLinkOpen;
    renderJetsonLink();
    refreshJetsonPanel();
  };
  document.getElementById("btnJetsonLinkCheck").onclick = () => jetsonAction("jetson-check");
  document.getElementById("btnJetsonLinkHud").onclick = () => openExternalHudSettings().catch((error) => showAppToast(error.message, { tone: "error" }));
  document.getElementById("jetsonLinkUsbInput").onchange = (event) => setJetsonUsbManagement(event.target);
  window.addEventListener("carrot:languagechange", () => { renderJetsonModel(); renderJetsonLink(); });
  document.addEventListener("visibilitychange", refreshJetsonPanel);
}

bindJetsonPanel();
