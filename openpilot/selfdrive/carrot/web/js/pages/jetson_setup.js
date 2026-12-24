"use strict";

// Tools › Jetson: update a connected Jetson, and turn a USB SSD on the comma into a Jetson disk.
// Both jobs run in services of their own on the comma. This page only starts them and shows what they report.
const JETSON_SETUP_API = "/api/jetson/setup";
const JETSON_SETUP_BUSY_MS = 2000;
const JETSON_SETUP_LOOK_MS = 5000;
const JETSON_SETUP_IDLE_MS = 20000;

const jetsonSetup = {
  value: null, look: null, open: false, timer: null, loading: false, again: false, acting: "", failure: { disk: null, update: null },
  checked: false, dismissed: "",
};

function jetsonSetupText(key, fallback = "", vars = null) {
  return getUIText(`jetson_${key}`, fallback, vars);
}

function jetsonSetupBytes(bytes) {
  const value = Number(bytes) || 0;
  if (value >= 1e12) return `${(value / 1e12).toFixed(1)} TB`;
  if (value >= 1e9) return `${(value / 1e9).toFixed(value >= 1e11 ? 0 : 1)} GB`;
  return `${Math.round(value / 1e6)} MB`;
}

function jetsonSetupRemaining(job) {
  if (!(job.rate > 0) || !(job.total > job.done)) return "";
  const minutes = Math.ceil((job.total - job.done) / job.rate / 60);
  if (minutes < 60) return jetsonSetupText("left_minutes", "about {count} min left", { count: minutes });
  return jetsonSetupText("left_hours", "about {hours} h {minutes} min left", { hours: Math.floor(minutes / 60), minutes: minutes % 60 });
}

function jetsonSetupReason(kind, error) {
  const code = String(error?.code || "unexpected").replaceAll("-", "_");
  const known = jetsonSetupText(`${kind}_error_${code}`);
  const words = known || jetsonSetupText(`${kind}_error_unexpected`, "Something went wrong");
  const detail = (!known || code === "unexpected") && error?.detail ? ` (${error.detail})` : "";
  return words + detail;
}

function jetsonDiskName(entry) {
  return [entry?.vendor, entry?.model].map((part) => String(part || "").trim()).filter(Boolean).join(" ") || jetsonSetupText("disk_unnamed", "USB disk");
}

function jetsonDiskHolds(entry) {
  const found = entry.contents;
  if (!found) return jetsonSetupText("disk_unreadable", "Could not read what is on it");
  if (found.jetson) return jetsonSetupText("disk_holds_jetson", "Holds a Jetson system now");
  if (!found.partitions?.length) return jetsonSetupText("disk_holds_nothing", "No partitions on it");
  const names = found.partitions.slice(0, 3).map((part) => [part.name, jetsonSetupBytes(part.size)].filter(Boolean).join(" ")).join(", ");
  return jetsonSetupText("disk_holds", "{count} partitions on it: {names}", { count: found.partitions.length, names });
}

/* What stops this disk from being used, or "". The comma checks all of it again. */
function jetsonDiskObstacle(entry, look) {
  if (!look.image) return "image";
  if (!look.car_off && !look.parked) return "car";
  if (entry.error || !entry.token) return "open";
  if (entry.read_only) return "read-only";
  if (entry.busy) return "busy";
  if (look.image.smallest && entry.size < look.image.smallest) return "small";
  if (look.network === "none") return "offline";
  return "";
}

/* One description of the disk part for both the row and the opened panel. */
function jetsonDiskView(value, look, failure) {
  const job = value?.disk;
  if (job && (job.state === "running" || job.state === "paused")) {
    const stage = jetsonSetupText(`disk_stage_${job.stage}`, job.stage);
    const paused = job.state === "paused" ? jetsonSetupText(`disk_wait_${job.reason}`, "Waiting") : "";
    const amount = job.total ? `${jetsonSetupBytes(job.done)} / ${jetsonSetupBytes(job.total)}` : "";
    const rate = job.rate > 0 && !paused ? `${jetsonSetupBytes(job.rate)}/s` : "";
    return { kind: "job", title: paused || stage, stage, percent: job.total ? Math.min(100, Math.floor(100 * job.done / job.total)) : null,
      amount: [amount, rate, paused ? "" : jetsonSetupRemaining(job)].filter(Boolean).join(" · "), disk: job.disk, paused: Boolean(paused) };
  }
  if (failure) return { kind: "error", title: jetsonSetupReason("disk", failure) };
  if (job?.state === "done") return { kind: "done", title: jetsonSetupText("disk_done", "The SSD is ready"), disk: job.disk };
  if (job?.state === "error") return { kind: "error", title: jetsonSetupReason("disk", job), disk: job.disk };
  if (job?.state === "cancelled") return { kind: "cancelled", title: jetsonSetupText("disk_cancelled", "Stopped"), disk: job.disk };
  return { kind: "idle" };
}

function jetsonUpdateView(value, acting, failure) {
  const text = jetsonSetupText;
  const job = value?.update;
  if (job?.state === "running") return { kind: "job", title: text(`update_stage_${job.stage}`, job.stage), sub: text("update_keep", "Keep the power and the cable as they are") };
  if (acting === "update-check") return { kind: "checking", title: text("update_title", "Jetson update"), sub: text("update_checking", "Checking the Jetson") };
  if (failure) {
    const absent = failure.code === "connection";
    return { kind: absent ? "absent" : "error", title: text("update_title", "Jetson update"), sub: jetsonSetupReason("update", failure), button: text("update_check", "Check") };
  }
  const seen = value?.seen?.fresh ? value.seen : null;
  if (job?.state === "error" && !(seen && !seen.needed)) {
    return { kind: "error", title: text("update_title", "Jetson update"), sub: jetsonSetupReason("update", job), button: text(seen?.needed ? "update_get" : "update_check", "Check") };
  }
  if (!seen) return { kind: "unknown", title: text("update_title", "Jetson update"), sub: text("update_unknown", "Not checked yet"), button: text("update_check", "Check") };
  const board = String(seen.model || "").replace(/^NVIDIA /, "").replace(/ (Engineering Reference )?Developer Kit.*$/, "");
  if (seen.blockers?.length) {
    const code = String(seen.blockers[0]).replaceAll("-", "_");
    return { kind: "blocked", title: text("update_title", "Jetson update"), sub: text(`update_blocked_${code}`, text("update_error_blocked", "This Jetson cannot be updated here")), button: text("update_check", "Check") };
  }
  if (seen.needed) return { kind: "needed", title: text("update_available", "A new version for the Jetson"), sub: board, button: text("update_get", "Get") };
  return { kind: "current", title: text("update_title", "Jetson update"), sub: [text("update_current", "Up to date"), board].filter(Boolean).join(" · "), button: text("update_check", "Check") };
}

function jetsonSetupActive() {
  return CURRENT_PAGE === "tools" && !document.hidden && Boolean(document.getElementById("jetsonSetup"));
}

function jetsonSetupElement(tag, className, words) {
  const element = document.createElement(tag);
  if (className) element.className = className;
  if (words != null) element.textContent = words;
  return element;
}

function jetsonSetupButton(words, onclick, className = "btn") {
  const button = jetsonSetupElement("button", className, words);
  button.type = "button";
  button.onclick = onclick;
  return button;
}

function renderJetsonDiskPanel(panel) {
  const text = jetsonSetupText;
  const { value, look, failure, acting } = jetsonSetup;
  const view = jetsonDiskView(value, look, failure.disk);
  const nodes = [];
  if (view.kind === "job") {
    nodes.push(jetsonSetupElement("strong", "jetson-setup__title", view.title));
    if (view.disk) nodes.push(jetsonSetupElement("p", "", `${jetsonDiskName(view.disk)} · ${jetsonSetupBytes(view.disk.size)}`));
    const bar = jetsonSetupElement("progress", "jetson-setup__progress");
    bar.max = 100;
    if (view.percent != null) bar.value = view.percent;
    bar.setAttribute("aria-label", view.stage);
    nodes.push(bar);
    if (view.amount) nodes.push(jetsonSetupElement("p", "jetson-setup__amount", view.amount));
    nodes.push(jetsonSetupElement("p", "", value.disk.in_p ? text("disk_keep_in_p", "Stay in P and leave the SSD plugged in. You can close this page.")
      : text("disk_keep", "Leave the SSD plugged in. You can close this page.")));
    const stop = jetsonSetupButton(text("disk_stop", "Stop"), stopJetsonDisk);
    stop.disabled = acting === "disk-cancel";
    nodes.push(stop);
    panel.replaceChildren(...nodes);
    return;
  }
  if (view.kind === "done") {
    nodes.push(jetsonSetupElement("strong", "jetson-setup__title", view.title));
    const steps = jetsonSetupElement("ol", "jetson-setup__steps");
    for (const key of ["disk_next_unplug", "disk_next_insert", "disk_next_power", "disk_next_connect"]) steps.append(jetsonSetupElement("li", "", text(key)));
    nodes.push(steps);
  } else if (view.kind !== "idle") {
    nodes.push(jetsonSetupElement("strong", view.kind === "error" ? "jetson-setup__title jetson-setup__title--error" : "jetson-setup__title", view.title));
    if (view.kind === "cancelled" || view.disk) nodes.push(jetsonSetupElement("p", "", text("disk_resume", "Starting again with the same SSD continues where it stopped.")));
  } else {
    nodes.push(jetsonSetupElement("p", "", text("disk_help", "Unplug what is on the comma's USB port and plug in the SSD enclosure. Works for Orin NX and Orin Nano.")));
  }
  if (!look) nodes.push(jetsonSetupElement("p", "", text("disk_looking", "Looking for the SSD")));
  else if (look.error) nodes.push(jetsonSetupElement("p", "jetson-setup__title--error", jetsonSetupReason("disk", { code: look.code, detail: look.error })));
  else if (!look.image) nodes.push(jetsonSetupElement("p", "", jetsonSetupReason("disk", { code: "image" })));
  else if (!look.disks?.length) nodes.push(jetsonSetupElement("p", "", text("disk_none", "No SSD on the comma's USB port yet. It shows up here by itself.")));
  for (const entry of look?.image ? look.disks || [] : []) {
    const obstacle = jetsonDiskObstacle(entry, look);
    const card = jetsonSetupElement("div", "jetson-setup__disk");
    card.append(jetsonSetupElement("strong", "", `${jetsonDiskName(entry)} · ${jetsonSetupBytes(entry.size)}`), jetsonSetupElement("p", "", jetsonDiskHolds(entry)));
    if (Number(entry.speed) > 0 && Number(entry.speed) < 5000) card.append(jetsonSetupElement("p", "", text("disk_slow", "Connected at USB 2 speed. It works, but takes much longer.")));
    if (obstacle) card.append(jetsonSetupElement("p", "jetson-setup__title--error", text(`disk_error_${obstacle.replaceAll("-", "_")}`)));
    const button = jetsonSetupButton(text("disk_make", "Make a Jetson SSD"), () => startJetsonDisk(entry), "btn btn--filled");
    button.disabled = Boolean(obstacle || acting);
    card.append(button);
    nodes.push(card);
  }
  panel.replaceChildren(...nodes);
}

function renderJetsonSetup() {
  if (!jetsonSetupActive()) return;
  const text = jetsonSetupText;
  const { value, look, open, acting, failure } = jetsonSetup;
  document.getElementById("jetsonSetupTitle").textContent = getUIText("tools_section_jetson", "Jetson");
  const update = document.getElementById("btnJetsonUpdate");
  const row = jetsonUpdateView(value, acting, failure.update);
  update.hidden = !value?.paired;
  update.disabled = Boolean(acting) || row.kind === "job" || row.kind === "checking";
  document.getElementById("jetsonUpdateLabel").textContent = row.title;
  document.getElementById("jetsonUpdateSub").textContent = row.sub || "";
  const pill = document.getElementById("jetsonUpdateAction");
  pill.textContent = row.button || "";
  pill.hidden = !row.button;
  update.dataset.state = row.kind;

  const disk = jetsonDiskView(value, look, failure.disk);
  document.getElementById("jetsonDiskLabel").textContent = text("disk_title", "Make a Jetson SSD");
  document.getElementById("jetsonDiskSub").textContent = disk.kind === "idle" ? text("disk_sub", "Plug an SSD into the comma and it becomes a Jetson disk")
    : disk.percent != null ? `${disk.title} · ${disk.percent}%` : disk.title;
  document.getElementById("btnJetsonDisk").setAttribute("aria-expanded", String(open));
  const panel = document.getElementById("jetsonDiskPanel");
  panel.hidden = !open;
  if (open) {
    // Rebuilding the panel would take the focus away from a button that is still the same.
    const signature = JSON.stringify([value?.disk && { ...value.disk, updated: 0, pid: 0 }, look, failure.disk, acting, typeof LANG === "string" ? LANG : ""]);
    if (panel.dataset.signature !== signature) {
      panel.dataset.signature = signature;
      renderJetsonDiskPanel(panel);
    }
  }
}

function jetsonSetupDelay() {
  const { value, open } = jetsonSetup;
  const states = [value?.disk?.state, value?.update?.state];
  if (states.includes("running") || states.includes("paused")) return JETSON_SETUP_BUSY_MS;
  return open ? JETSON_SETUP_LOOK_MS : JETSON_SETUP_IDLE_MS;
}

async function refreshJetsonSetup() {
  clearTimeout(jetsonSetup.timer);
  jetsonSetup.timer = null;
  if (!jetsonSetupActive()) return;
  if (jetsonSetup.loading) {
    jetsonSetup.again = true;
    return;
  }
  jetsonSetup.loading = true;
  try {
    const value = await getJson(JETSON_SETUP_API + (jetsonSetup.open && !jetsonSetup.acting ? "?look=1" : ""));
    jetsonSetup.value = value;
    if (value.look) jetsonSetup.look = value.look;
    document.getElementById("jetsonSetup").hidden = false;
  } catch (error) {
    // Pages opened through a relay may not manage the Jetson. They simply do not get the section.
    if (error.status === 403) document.getElementById("jetsonSetup").hidden = true;
  } finally {
    jetsonSetup.loading = false;
  }
  renderJetsonSetup();
  if (!jetsonSetupActive()) return;
  if (jetsonSetup.again) {
    jetsonSetup.again = false;
    refreshJetsonSetup();
    return;
  }
  jetsonSetup.timer = setTimeout(refreshJetsonSetup, jetsonSetupDelay());
  const { value, checked } = jetsonSetup;
  if (value?.paired && !checked && !value.seen?.fresh && value.update?.state !== "running") {
    jetsonSetup.checked = true;  // Once per visit. After that the owner asks.
    checkJetsonUpdate();
  }
}

async function jetsonSetupAction(action, body = {}) {
  const kind = action.startsWith("disk") ? "disk" : "update";
  if (jetsonSetup.acting || !jetsonSetup.value) return false;
  jetsonSetup.acting = action;
  jetsonSetup.failure[kind] = null;
  renderJetsonSetup();
  try {
    await requestJson(JETSON_SETUP_API, {
      method: "POST", headers: { "Content-Type": "application/json", "X-HL-CSRF": jetsonSetup.value.csrf },
      body: JSON.stringify({ action, confirmed: true, ...body }),
    });
    return true;
  } catch (error) {
    jetsonSetup.failure[kind] = { code: error.payload?.code || "unexpected", detail: error.payload?.error || error.message };
    return false;
  } finally {
    jetsonSetup.acting = "";
    renderJetsonSetup();
    refreshJetsonSetup();
  }
}

function checkJetsonUpdate() {
  return jetsonSetupAction("update-check");
}

async function pressJetsonUpdate() {
  const view = jetsonUpdateView(jetsonSetup.value, jetsonSetup.acting, jetsonSetup.failure.update);
  const needed = jetsonSetup.value?.seen?.fresh && jetsonSetup.value.seen.needed && !jetsonSetup.value.seen.blockers?.length;
  if (view.kind !== "needed" && !(view.kind === "error" && needed)) return checkJetsonUpdate();
  if (!await appConfirm(jetsonSetupText("update_confirm", "Replace the programs on the Jetson with the ones for this comma?"),
    { title: jetsonSetupText("update_title", "Jetson update"), confirmLabel: jetsonSetupText("update_get", "Get") })) return false;
  return jetsonSetupAction("update-start");
}

async function startJetsonDisk(entry) {
  const text = jetsonSetupText;
  const { look } = jetsonSetup;
  const lines = [text("disk_confirm", "Everything on {name} ({size}) will be erased. This cannot be undone.", { name: jetsonDiskName(entry), size: jetsonSetupBytes(entry.size) }),
    jetsonDiskHolds(entry)];
  if (look.image.download) lines.push(text("disk_confirm_download", "Downloads about {size}.", { size: jetsonSetupBytes(look.image.download) }));
  const metered = look.network === "metered";
  const mobile = look.network === "mobile";
  if (mobile) lines.push(text("disk_confirm_mobile", "The comma is on LTE. This uses up that much mobile data and can take over an hour."));
  if (metered) lines.push(text("disk_confirm_metered", "This Wi-Fi is marked as metered, such as a phone hotspot. It may use up mobile data."));
  const inP = !look.car_off;
  if (inP) lines.push(text("disk_confirm_in_p", "Until it is done, the driving models, cameras, recording, external cluster and phone navigation are off and openpilot cannot engage. Shifting out of P stops it and starts them again."));
  if (!await appConfirm(lines.join("\n\n"), { title: text("disk_title", "Make a Jetson SSD"), confirmLabel: text("disk_erase", "Erase and make") })) return false;
  return jetsonSetupAction("disk-start", { disk: entry.name, token: entry.token,
    ...(metered ? { metered: true } : {}), ...(mobile ? { mobile: true } : {}), ...(inP ? { in_p: true } : {}) });
}

async function stopJetsonDisk() {
  if (!await appConfirm(jetsonSetupText("disk_stop_confirm", "Stop now? The SSD cannot be used until it is finished."),
    { title: jetsonSetupText("disk_title", "Make a Jetson SSD"), confirmLabel: jetsonSetupText("disk_stop", "Stop") })) return false;
  return jetsonSetupAction("disk-cancel");
}

function toggleJetsonDisk() {
  jetsonSetup.open = !jetsonSetup.open;
  if (jetsonSetup.open) jetsonSetup.failure.disk = null;
  renderJetsonSetup();
  refreshJetsonSetup();
}

function bindJetsonSetup() {
  const update = document.getElementById("btnJetsonUpdate");
  if (!update) return;
  update.onclick = pressJetsonUpdate;
  document.getElementById("btnJetsonDisk").onclick = toggleJetsonDisk;
  window.addEventListener("carrot:pagechange", () => {
    jetsonSetup.checked = false;
    refreshJetsonSetup();
  });
  window.addEventListener("carrot:languagechange", renderJetsonSetup);
  document.addEventListener("visibilitychange", refreshJetsonSetup);
  refreshJetsonSetup();
}

bindJetsonSetup();
