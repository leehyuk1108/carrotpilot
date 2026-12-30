"use strict";

// Tools › Jetson: update a connected Jetson, and turn a USB SSD on the comma into a Jetson disk.
// Both jobs run in services of their own on the comma. This page only starts them and shows what they report.
const JETSON_SETUP_API = "/api/jetson/setup";
const JETSON_SETUP_BUSY_MS = 2000;
const JETSON_SETUP_LOOK_MS = 5000;
const JETSON_SETUP_IDLE_MS = 20000;
const JETSON_SETUP_AWAY_MS = 60000;
const JETSON_IMAGE_SEEN_KEY = "jetson_image_ready_seen";

const jetsonSetup = {
  value: null, look: null, open: false, timer: null, loading: false, again: false, acting: "", failure: { disk: null, update: null, image: null },
  checked: false, dismissed: "", blocked: "", log: null, logs: 0, logAsked: "",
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
  if (found.jetson) return jetsonSetupText("disk_holds_jetson", "Holds a Jetson system now. Making the SSD erases it and installs a new one");
  if (found.unfinished) return found.resumes ? jetsonSetupText("disk_holds_unfinished", "This SSD was not finished. Start again and it continues")
    : jetsonSetupText("disk_holds_unfinished_old", "This SSD was not finished. Start again to make it anew");
  if (!found.partitions?.length) return jetsonSetupText("disk_holds_nothing", "No partitions found. A new SSD can be used as it is. One that was used before may still hold data");
  const names = found.partitions.slice(0, 3).map((part) => [part.name, jetsonSetupBytes(part.size)].filter(Boolean).join(" ")).join(", ");
  return jetsonSetupText("disk_holds", "{count} partitions on it: {names}", { count: found.partitions.length, names });
}

/* What the last Jetson with this SSD said about its boot firmware (tools/jetlink/jetson_firmware.py). "" for an SSD that has no such report. */
function jetsonDiskBoard(entry) {
  const text = jetsonSetupText;
  const report = entry.contents?.firmware;
  if (!report) return entry.contents?.jetson && report === null ? text("board_none", "This SSD cannot check or update the boot firmware (QSPI) of a Jetson. If a new Orin Nano does not start from it, make the SSD again") : "";
  const { last } = report;
  if (!last) return text("board_never", "No Jetson has started from this SSD yet. If one was turned on with it, its boot firmware (QSPI) is missing or it cannot read the SSD");
  const words = { version: last.firmware, target: last.target, board: last.board };
  if (last.state === "ready") {
    // "try" is of this very board: 0 when it had that version already. The version before could be that of another board of its kind.
    const updated = Number(last.try) > 0 && (report.earlier || []).some((item) => item.state === "updating" && item.board === last.board && item.target === last.firmware);
    return updated ? text("board_updated", "This SSD updated the boot firmware (QSPI) of the last Jetson to {version}", words)
      : text("board_ready", "The boot firmware (QSPI) of the last Jetson is {version}, which is fine", words);
  }
  if (last.state === "updating") return text("board_updating", "The boot firmware (QSPI) of the last Jetson is {version}. Its update to {target} was not finished. Put the SSD back in and leave the power on", words);
  // It gives up after three times, whatever the reason: the firmware itself, or a system on the SSD that does not start with the new one.
  // Then the start right before was with the new one. Further back it could be that of another board of its kind.
  const [before] = report.earlier || [];
  const back = last.reason === "gave-up" && before?.state === "ready" && before.board === last.board && Number(before.try) > 0;
  const reason = text(`board_error_${back ? "went_back" : String(last.reason).replaceAll("-", "_")}`, "", words) || last.reason;
  if (last.firmware === "0.0.0") return reason;
  return `${text("board_low", "The boot firmware (QSPI) of the last Jetson is {version}, too old for this SSD", words)}. ${reason}`;
}

/* What the SSD job did until its error, one line per step: [seconds, words, kind]. The kernel's own words stay as they are. */
function jetsonLogRows(log) {
  const text = jetsonSetupText;
  const stage = (entry) => text(`disk_stage_${entry.stage}`, entry.stage || "");
  const spent = (seconds) => seconds < 90 ? text("log_seconds", "{count} s", { count: Math.round(seconds) }) : text("log_minutes", "{count} min", { count: Math.round(seconds / 60) });
  const words = {
    start: (entry) => [text("log_start", "Started"), jetsonSetupBytes(entry.disk?.size), Number(entry.disk?.speed) > 0 && `USB ${entry.disk.speed} Mbps`,
      entry.disk?.usb, entry.in_p ? text("log_in_p", "in P") : text("log_off", "car off"), entry.version].filter(Boolean).join(" · "),
    stage: (entry) => stage(entry) + (entry.total ? ` · ${jetsonSetupBytes(entry.total)}` : ""),
    progress: (entry) => [entry.reason ? text(`disk_wait_${entry.reason}`, "Waiting") : stage(entry), entry.total && `${Math.floor(100 * entry.done / entry.total)}%`,
      entry.rate > 0 && !entry.reason && `${jetsonSetupBytes(entry.rate)}/s`].filter(Boolean).join(" · "),
    wait: (entry) => text(`disk_wait_${entry.reason}`, "Waiting"),
    go: (entry) => text("log_go", "Goes on after {time}", { time: spent(entry.waited) }),
    retry: (entry) => text("log_retry", "Download failed, trying again: {detail}", { detail: entry.detail }),
    erased: () => text("log_erased", "Erased the SSD"),
    firmware: (entry) => entry.here ? text("log_firmware_here", "Has the Jetson boot firmware files") : text("log_firmware_missing", "Goes on without the Jetson boot firmware files"),
    kernel: (entry) => entry.text,
    less: () => text("log_less", "The same happens too often. From here on there is only a line a minute"),
    error: (entry) => [`${text("log_error", "Error")}: ${entry.code}`, entry.detail,  // What to do about it is above the log.
      stage(entry) + (entry.total ? ` ${Math.floor(100 * entry.done / entry.total)}%` : ""), entry.where].filter(Boolean).join(" · "),
    stopped: (entry) => entry.why ? `${text("log_ended", "The comma ended the job")}: ${text(`log_why_${entry.why}`.toLowerCase(), entry.why)}` : text("disk_cancelled", "Stopped"),
    cut: () => text("log_cut", "Nothing after this. The comma probably lost its power about here"),
    gone: (entry) => entry.why === "memory" ? text("log_gone_memory", "The comma ended the program: it used more memory than it may")
      : text("log_gone", "Nothing after this. The program ended without saying why"),
  };
  return log.lines.map((entry) => [entry.t, words[entry.event]?.(entry) || entry.event, ["error", "cut", "gone"].includes(entry.event) ? "error" : entry.event]);
}

function jetsonLogClock(seconds) {
  const time = new Date(seconds * 1000);
  return [time.getHours(), time.getMinutes(), time.getSeconds()].map((part) => String(part).padStart(2, "0")).join(":");
}

/* Only what the box shows. The words of the error are those of the page, without what a server or a command said. */
async function copyJetsonLog(log, job, list) {
  const day = new Date(log.at * 1000);
  const title = [jetsonSetupText("log_title", "What happened until it stopped"), [day.getFullYear(), day.getMonth() + 1, day.getDate()].map((part) => String(part).padStart(2, "0")).join("-"),
    log.commit].filter(Boolean).join(" · ");
  const rows = jetsonLogRows(log).map(([at, words]) => `${jetsonLogClock(log.at + at)} ${words}`);
  if (await copyToClipboard([title, jetsonSetupReason("disk", { code: job.code }), ...rows].join("\n"))) {
    showAppToast(jetsonSetupText("log_copied", "Copied"), { tone: "success" });
    return;
  }
  window.getSelection()?.selectAllChildren(list);  // Ready to be copied by hand
  showAppToast(jetsonSetupText("log_not_copied", "Could not copy. The log is selected: copy it from there"), { tone: "error" });
}

function renderJetsonLog(log, job) {
  const text = jetsonSetupText;
  const box = jetsonSetupElement("div", "jetson-setup__log");
  const list = jetsonSetupElement("ol", "jetson-setup__log-lines");
  list.setAttribute("tabindex", "0");  // Scrolls with the keyboard too
  list.setAttribute("aria-label", text("log_title", "What happened until it stopped"));
  for (const [at, words, kind] of jetsonLogRows(log)) {
    const row = jetsonSetupElement("li", kind === "error" ? "jetson-setup__title--error" : "");
    row.append(jetsonSetupElement("time", "", jetsonLogClock(log.at + at)), jetsonSetupElement("span", "", words));
    list.append(row);
  }
  box.append(jetsonSetupElement("strong", "", text("log_title", "What happened until it stopped")), list, jetsonSetupButton(text("log_copy", "Copy"), () => copyJetsonLog(log, job, list)));
  return [box, list];
}

/* The log of the job that the page tells about. Once is enough, unless the job was still writing its last lines. The page does not
   wait for it: the error itself and what to do come first. */
async function loadJetsonLog(job) {
  const name = job?.state === "error" ? job.log : null;
  if (!name) jetsonSetup.log = null;
  else if (jetsonSetup.logAsked !== name && (jetsonSetup.log?.name !== name || jetsonSetup.log.open)) {
    jetsonSetup.logAsked = name;
    try {
      const { log } = await getJson(`${JETSON_SETUP_API}/log`);
      const now = jetsonSetup.value?.disk;
      if (log?.name === name && now?.state === "error" && now.log === name) {  // Another job may have begun or ended since.
        jetsonSetup.log = log;
        jetsonSetup.logs += 1;  // Something new to draw
        renderJetsonSetup();
      }
    } catch {}  // Only more words for the error that is shown anyway. The next look asks again.
    if (jetsonSetup.logAsked === name) jetsonSetup.logAsked = "";
  }
}

/* What stops this disk from being used, or "". The comma checks all of it again. */
function jetsonDiskObstacle(entry, look) {
  if (!look.image) return "image";
  if (!look.car_off && !look.parked) return "car";
  if (entry.error || !entry.token) return "open";
  if (entry.read_only) return "read-only";
  if (entry.busy) return "busy";
  if (look.image.smallest && entry.size < look.image.smallest) return "small";
  if (look.network === "none" && !look.image.stored) return "offline";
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

/* The image that is downloaded ahead of time. "none" can still have a part of it. */
function jetsonImageView(value, failure) {
  const text = jetsonSetupText;
  const image = value?.image;
  if (!image) return { kind: "none" };
  const total = Number(image.total) || 0;
  const done = Math.min(Number(image.done) || 0, total);
  const percent = total ? Math.floor(100 * done / total) : 0;
  const stored = Number(image.stored) || 0;  // Also what an older version left
  if (image.state === "done") return { kind: "done", title: text("image_done", "The files are here. Plug in the SSD"), done, stored, getting: image.getting === true };
  if (image.state === "none") return { kind: failure ? "error" : "none", title: failure ? jetsonSetupReason("image", failure)
    : stored && !done ? text("image_new", "There is a new version of the Jetson SSD files") : "", done, total, stored };
  if (image.state === "error") return { kind: "error", title: jetsonSetupReason("image", { code: image.reason }), done, total, wanted: true };
  const paused = image.state === "paused";
  return { kind: "job", percent, done, total, title: paused ? text(`image_wait_${image.reason}`, "Waiting") : text("image_getting", "Downloading the files"),
    amount: [`${jetsonSetupBytes(done)} / ${jetsonSetupBytes(total)}`, image.rate > 0 && !paused ? `${jetsonSetupBytes(image.rate)}/s` : "",
      paused ? "" : jetsonSetupRemaining({ ...image, done, total })].filter(Boolean).join(" · ") };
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
  if (seen.needed) {
    const auto = value.auto ? text(`update_auto_${value.auto}`) : "";  // The comma installs it by itself (server/features/jetson_auto_update.py).
    return { kind: "needed", title: text("update_available", "A new version for the Jetson"), sub: [auto, board].filter(Boolean).join(" · "), button: text("update_get", "Get") };
  }
  return { kind: "current", title: text("update_title", "Jetson update"), sub: [text("update_current", "Up to date"), board].filter(Boolean).join(" · "), button: text("update_check", "Check") };
}

/* Why this page got no answer. The section says so: hidden, its owner would never find out how to set up a first Jetson. */
function jetsonSetupBlocked(error) {
  if (error?.status === 403) return "address";
  if (error?.status === 404) return "restart";  // Updated, but the server from before the update still runs.
  return jetsonSetup.value ? "" : "answer";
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

function renderJetsonImage(view, made = false) {
  const text = jetsonSetupText;
  const box = jetsonSetupElement("div", "jetson-setup__disk");
  const button = (words, action, className) => {
    const element = jetsonSetupButton(words, action, className);
    element.disabled = Boolean(jetsonSetup.acting);
    return element;
  };
  const remove = () => button(text("image_delete", "Delete the files ({size})", { size: jetsonSetupBytes(view.stored) }), deleteJetsonImage);
  const title = made && view.kind === "done" ? text("image_kept", "The files are still on the comma") : view.title;
  if (title) box.append(jetsonSetupElement("strong", view.kind === "error" ? "jetson-setup__title--error" : "", title));
  if (view.kind === "job") {
    const bar = jetsonSetupElement("progress", "jetson-setup__progress");
    bar.max = 100;
    bar.value = view.percent;
    bar.setAttribute("aria-label", view.title);
    box.append(bar, jetsonSetupElement("p", "jetson-setup__amount", view.amount),
      jetsonSetupElement("p", "", text("image_keep", "It goes on while you drive, and after the comma was off.")), button(text("disk_stop", "Stop"), stopJetsonImage));
  } else if (view.kind === "done") {
    box.append(jetsonSetupElement("p", "", made ? text("image_kept_help", "Another SSD can be made from them. Otherwise you can delete them.")
      : text("image_done_help", "Making the SSD needs no more download.")));
    if (view.getting) box.append(jetsonSetupElement("p", "", text("image_firmware", "The boot firmware files for a new Orin Nano are still on their way.")), button(text("disk_stop", "Stop"), stopJetsonImage));
    box.append(remove());
  } else {
    box.append(jetsonSetupElement("p", "", text("image_help", "Download the files ({size}) now, also while driving, and the SSD takes only minutes later.", { size: jetsonSetupBytes(view.total) })));
    if (!view.wanted) box.append(button(view.done ? text("image_continue", "Continue the download") : text("image_get", "Download now"), getJetsonImage, "btn btn--filled"));
    else box.append(button(text("disk_stop", "Stop"), stopJetsonImage));
    if (view.stored) box.append(remove());
  }
  return box;
}

function renderJetsonDiskPanel(panel) {
  const text = jetsonSetupText;
  const { value, look, failure, acting, blocked } = jetsonSetup;
  if (blocked) {
    panel.replaceChildren(jetsonSetupElement("p", "", text(`blocked_${blocked}_help`)));
    return;
  }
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
    if (value.disk.firmware === true) nodes.push(jetsonSetupElement("p", "", text("board_help", "A new Orin Nano can have an old boot firmware (QSPI). The SSD then updates it by itself. The Jetson restarts a few times, which can take 15 minutes. Do not turn it off meanwhile.")));
    if (value.disk.firmware === false) nodes.push(jetsonSetupElement("p", "", text("board_missing", "The boot firmware (QSPI) files could not be downloaded, so this SSD cannot update an old Jetson. A Jetson that worked before does not need them.")));
  } else if (view.kind !== "idle") {
    nodes.push(jetsonSetupElement("strong", view.kind === "error" ? "jetson-setup__title jetson-setup__title--error" : "jetson-setup__title", view.title));
    // Perhaps another SSD is plugged in now. Whether one continues is only known from the SSD itself: its card below says it.
    if (view.disk) nodes.push(jetsonSetupElement("p", "", text("disk_was", "It was this SSD: {name}", { name: `${jetsonDiskName(view.disk)} · ${jetsonSetupBytes(view.disk.size)}` })));
  }
  const { log } = jetsonSetup;
  const [box, list] = view.kind === "error" && !failure.disk && log && log.name === value?.disk?.log ? renderJetsonLog(log, value.disk) : [];
  if (box) nodes.push(box);
  if (value?.image) nodes.push(renderJetsonImage(jetsonImageView(value, failure.image), view.kind === "done"));
  if (view.kind === "idle") {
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
    const board = jetsonDiskBoard(entry);
    if (board) card.append(jetsonSetupElement("p", "", board));
    if (Number(entry.speed) > 0 && Number(entry.speed) < 5000) card.append(jetsonSetupElement("p", "", text("disk_slow", "Connected at USB 2 speed. It works, but takes much longer.")));
    if (obstacle) card.append(jetsonSetupElement("p", "jetson-setup__title--error", text(`disk_error_${obstacle.replaceAll("-", "_")}`)));
    const button = jetsonSetupButton(text("disk_make", "Make a Jetson SSD"), () => startJetsonDisk(entry), "btn btn--filled");
    button.disabled = Boolean(obstacle || acting);
    card.append(button);
    nodes.push(card);
  }
  const shown = panel.jetsonLog?.name === log?.name ? panel.jetsonLog?.list : null;
  const before = shown && shown.scrollTop + shown.clientHeight < shown.scrollHeight - 4 ? shown.scrollTop : null;  // At the end it stays there.
  panel.replaceChildren(...nodes);
  panel.jetsonLog = list ? { name: log.name, list } : null;
  if (list) list.scrollTop = before ?? list.scrollHeight;  // The end says why.
}

function renderJetsonSetup() {
  if (!jetsonSetupActive()) return;
  const text = jetsonSetupText;
  const { value, look, open, acting, failure, blocked } = jetsonSetup;
  document.getElementById("jetsonSetupTitle").textContent = getUIText("tools_section_jetson", "Jetson");
  globalThis.renderJetsonLink?.();
  const update = document.getElementById("btnJetsonUpdate");
  const row = jetsonUpdateView(value, acting, failure.update);
  update.hidden = !value?.paired || Boolean(blocked);
  update.disabled = Boolean(acting) || row.kind === "job" || row.kind === "checking";
  document.getElementById("jetsonUpdateLabel").textContent = row.title;
  document.getElementById("jetsonUpdateSub").textContent = row.sub || "";
  const pill = document.getElementById("jetsonUpdateAction");
  pill.textContent = row.button || "";
  pill.hidden = !row.button;
  update.dataset.state = row.kind;
  globalThis.setUpdateHistoryTime?.("jetson", update.hidden ? null : value.last);

  const disk = jetsonDiskView(value, look, failure.disk);
  document.getElementById("jetsonDiskLabel").textContent = text("disk_title", "Make a Jetson SSD");
  const image = jetsonImageView(value, null);
  document.getElementById("jetsonDiskSub").textContent = blocked ? text(`blocked_${blocked}`) : disk.kind === "idle"
    ? image.kind === "job" ? `${image.title} · ${image.percent}%` : image.title || text("disk_sub", "Plug an SSD into the comma and it becomes a Jetson disk")
    : disk.percent != null ? `${disk.title} · ${disk.percent}%` : disk.title;
  document.getElementById("btnJetsonDisk").setAttribute("aria-expanded", String(open));
  const panel = document.getElementById("jetsonDiskPanel");
  panel.hidden = !open;
  if (open) {
    // Rebuilding the panel would take the focus away from a button that is still the same.
    const signature = JSON.stringify([value?.disk && { ...value.disk, updated: 0, pid: 0 }, value?.image, look, failure.disk, failure.image, acting, blocked, jetsonSetup.log?.name, jetsonSetup.logs, typeof LANG === "string" ? LANG : ""]);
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
  if (open && jetsonImageView(value, null).kind === "job") return JETSON_SETUP_BUSY_MS;
  return open ? JETSON_SETUP_LOOK_MS : JETSON_SETUP_IDLE_MS;
}

/* Once in every browser: the download took a while, and the owner is probably on another page by now. */
function announceJetsonImage(value) {
  const image = value?.image;
  try {
    if (image?.state !== "done") {
      if (image) localStorage.removeItem(JETSON_IMAGE_SEEN_KEY);
      return;
    }
    if (localStorage.getItem(JETSON_IMAGE_SEEN_KEY) === image.version) return;
    localStorage.setItem(JETSON_IMAGE_SEEN_KEY, image.version);
  } catch {
    return;
  }
  showAppToast(jetsonSetupText("image_done_toast", "The Jetson SSD files are here. Plug the SSD into the comma"), { tone: "success", duration: 8000 });
}

/* On the other pages only a download that was asked for is worth a look, and only now and then. */
async function watchJetsonImage() {
  if (!document.hidden) {
    try {
      const value = await getJson(JETSON_SETUP_API);
      jetsonSetup.value = value;
      announceJetsonImage(value);
    } catch (error) {
      if (error.status === 403) return;  // Pages opened through a relay may not see it.
    }
  }
  if (jetsonSetupActive() || jetsonSetup.timer) return;
  if (!jetsonSetup.value || jetsonImageView(jetsonSetup.value, null).kind === "job") jetsonSetup.timer = setTimeout(refreshJetsonSetup, JETSON_SETUP_AWAY_MS);
}

async function refreshJetsonSetup() {
  clearTimeout(jetsonSetup.timer);
  jetsonSetup.timer = null;
  if (!jetsonSetupActive()) {
    if (!jetsonSetup.value || jetsonImageView(jetsonSetup.value, null).kind === "job") await watchJetsonImage();
    return;
  }
  if (jetsonSetup.loading) {
    jetsonSetup.again = true;
    return;
  }
  jetsonSetup.loading = true;
  if (!jetsonSetup.value) renderJetsonSetup();
  try {
    const value = await getJson(JETSON_SETUP_API + (jetsonSetup.open && !jetsonSetup.acting ? "?look=1" : ""));
    jetsonSetup.value = value;
    jetsonSetup.blocked = "";
    if (value.look) jetsonSetup.look = value.look;
    if (jetsonSetup.open) loadJetsonLog(value.disk);
    announceJetsonImage(value);
  } catch (error) {
    jetsonSetup.blocked = jetsonSetupBlocked(error);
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
  if (jetsonSetup.blocked === "address") return;  // The address of this page does not change.
  jetsonSetup.timer = setTimeout(refreshJetsonSetup, jetsonSetupDelay());
  const { value, checked, blocked } = jetsonSetup;
  if (value?.paired && !value.asleep && !blocked && !checked && !value.seen?.fresh && value.update?.state !== "running") {
    jetsonSetup.checked = true;  // Once per visit. After that the owner asks.
    checkJetsonUpdate({ auto: true });  // Nobody pressed anything, so it keeps no Jetson awake that is about to sleep.
  }
}

async function jetsonSetupAction(action, body = {}) {
  const kind = action.split("-")[0];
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

function checkJetsonUpdate(body) {
  return jetsonSetupAction("update-check", body);
}

async function pressJetsonUpdate() {
  const view = jetsonUpdateView(jetsonSetup.value, jetsonSetup.acting, jetsonSetup.failure.update);
  const needed = jetsonSetup.value?.seen?.fresh && jetsonSetup.value.seen.needed && !jetsonSetup.value.seen.blockers?.length;
  if (view.kind !== "needed" && !(view.kind === "error" && needed)) return checkJetsonUpdate();
  const words = [jetsonSetupText("update_confirm", "Replace the programs on the Jetson with the ones for this comma?"),
    jetsonSetup.value?.asleep ? jetsonSetupText("model_asleep_work") : ""].filter(Boolean).join("\n\n");
  if (!await appConfirm(words,
    { title: jetsonSetupText("update_title", "Jetson update"), confirmLabel: jetsonSetupText("update_get", "Get") })) return false;
  return jetsonSetupAction("update-start");
}

async function getJetsonImage() {
  const text = jetsonSetupText;
  const { version } = jetsonSetup.value.image;  // The one that the popup tells the size of
  const firmware = Number(jetsonSetup.value.image.firmware) || 0;
  const view = jetsonImageView(jetsonSetup.value, null);
  const lines = [text("image_confirm", "Downloads about {size}. It goes on while you drive, and continues after the comma was off.", { size: jetsonSetupBytes(view.total - view.done) }),
    text("image_confirm_mobile", "Without Wi-Fi it uses LTE or a phone hotspot, and up to that much data."),
    text("image_confirm_space", "When the comma runs out of space, its oldest drive recordings are deleted first.")];
  if (firmware) lines.splice(2, 0, text("image_confirm_firmware", "The boot firmware files for a new Orin Nano ({size}) come after that.", { size: jetsonSetupBytes(firmware) }));
  if (!await appConfirm(lines.join("\n\n"), { title: text("image_title", "Download the Jetson SSD files"), confirmLabel: text("update_get", "Get") })) return false;
  return jetsonSetupAction("image-get", { version });
}

function stopJetsonImage() {
  return jetsonSetupAction("image-stop");  // What is here stays, so there is nothing to ask.
}

async function deleteJetsonImage() {
  const text = jetsonSetupText;
  if (!await appConfirm(text("image_delete_confirm", "Delete the downloaded files? Making an SSD then needs the download again."),
    { title: text("image_title", "Download the Jetson SSD files"), confirmLabel: text("image_delete_yes", "Delete") })) return false;
  return jetsonSetupAction("image-delete");
}

async function startJetsonDisk(entry) {
  const text = jetsonSetupText;
  const { look } = jetsonSetup;
  const lines = [text("disk_confirm", "Everything on {name} ({size}) will be erased. This cannot be undone.", { name: jetsonDiskName(entry), size: jetsonSetupBytes(entry.size) }),
    jetsonDiskHolds(entry)];
  const image = jetsonSetup.value?.image;
  const stored = Boolean(look.image.stored);
  const left = look.image.download - Math.min(Number(image?.done) || 0, look.image.download);
  const firmware = Number(look.image.firmware) || 0;
  const needed = Boolean(look.image.download && (!stored || firmware));
  if (needed) lines.push(text("disk_confirm_download", "Downloads about {size}.", { size: jetsonSetupBytes((stored ? 0 : left) + firmware) }));
  const metered = look.network === "metered";
  const mobile = look.network === "mobile";
  if (mobile && needed) lines.push(stored ? text("disk_confirm_mobile_firmware", "The comma is on LTE. This uses up that much LTE or phone hotspot data.")
    : text("disk_confirm_mobile", "The comma is on LTE. This uses up that much LTE or phone hotspot data and can take over an hour."));
  if (metered && needed) lines.push(text("disk_confirm_metered", "This Wi-Fi is marked as metered, such as a phone hotspot. It may use up mobile data."));
  const inP = !look.car_off;
  if (inP) lines.push(text("disk_confirm_in_p", "Until it is done, the driving models, cameras, recording, external cluster and phone navigation are off and openpilot cannot engage. Shifting out of P stops it and starts them again."));
  if (!await appConfirm(lines.join("\n\n"), { title: text("disk_title", "Make a Jetson SSD"), confirmLabel: text("disk_erase", "Erase and make") })) return false;
  return jetsonSetupAction("disk-start", { disk: entry.name, token: entry.token, version: look.image.version,
    // This is the yes to the image, 3.7 GB. The firmware files need none: with the image here, nothing else may come over LTE.
    ...(metered && !stored ? { metered: true } : {}), ...(mobile && !stored ? { mobile: true } : {}), ...(inP ? { in_p: true } : {}) });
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
