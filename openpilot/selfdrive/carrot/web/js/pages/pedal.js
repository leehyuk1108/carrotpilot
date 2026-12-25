"use strict";

// Tools › Comma pedal: shows only with a pedal in the car, and flashes the firmware for this car over CAN.
// The comma does the work (selfdrive/pandad/pedal_flash.py). This page starts it and shows what it reports.
const PEDAL_API = "/api/pedal";
const PEDAL_BUSY_MS = 700;
const PEDAL_LOOK_MS = 2000;
const PEDAL_IDLE_MS = 20000;
const PEDAL_OFF_LIMIT = 10;  // % between the two sensors; more and the car may report a fault

const pedal = { value: null, open: false, timer: null, loading: false, again: false, acting: false, failure: "" };

function pedalText(key, fallback = "", vars = null) {
  return getUIText(`pedal_${key}`, fallback, vars);
}

function pedalReason(code) {
  return pedalText(`error_${String(code || "unexpected").replaceAll("-", "_")}`) || pedalText("error_unexpected", "Something went wrong");
}

function pedalActive() {
  return CURRENT_PAGE === "tools" && !document.hidden && Boolean(document.getElementById("pedalSetup"));
}

/* One description for both the row and the opened panel. */
function pedalView(value, failure) {
  const calibration = value?.calibration;
  const unfit = pedalText("cal_unfinished", "The calibration is not finished. Do not drive");
  // What a calibration flashed is its own business (pedal_calibration.js) unless it runs, or left the panda open
  const job = ["measure", "fitted"].includes(value?.job?.image) && value.job.state !== "running" && value.job.code !== "open" ? null : value?.job;
  if (job?.state === "running") {
    const title = calibration?.touched || ["measure", "fitted"].includes(job.image) ? unfit : pedalText(`stage_${job.stage}`, job.stage);
    return { kind: "job", title, percent: job.stage === "write" ? job.percent : null };
  }
  if (job?.code === "open") {
    const drive = calibration?.touched ? `${unfit}. ` : "";
    return { kind: "error", title: drive + pedalReason("open") };
  }
  if (calibration?.touched) return { kind: "error", title: unfit };
  if (failure) return { kind: "error", title: pedalReason(failure) };
  if (job?.state === "done") return { kind: "done", title: pedalText("done", "The firmware is on the pedal") };
  if (value?.record?.state === "unfinished") return { kind: "error", title: pedalText("unfinished", "The firmware is not complete. Flash it again"), code: job?.code };
  if (job?.state === "error") return { kind: "error", title: pedalReason(job.code) };
  if (calibration?.step === "done" && value.record?.image === "fitted") return { kind: "idle", title: pedalText("cal_fitted", "The firmware made for this car was flashed") };
  if (value?.known && !value.image) return { kind: "idle", title: pedalText("no_image", "There is no verified firmware") };
  return { kind: "idle", title: value?.live ? pedalText("connected", "Connected") : pedalText("known", "Fitted to this car") };
}

function pedalElement(tag, className, words) {
  const element = document.createElement(tag);
  if (className) element.className = className;
  if (words != null) element.textContent = words;
  return element;
}

function renderPedalPanel(panel) {
  const text = pedalText;
  const { value, acting, failure } = pedal;
  const view = pedalView(value, failure);
  // Idle, the row above says it already
  const nodes = view.kind === "idle" ? [] : [pedalElement("strong", view.kind === "error" ? "jetson-setup__title--error" : "", view.title)];
  if (view.kind === "job") {
    const bar = pedalElement("progress", "jetson-setup__progress");
    bar.max = 100;
    if (view.percent != null) bar.value = view.percent;
    bar.setAttribute("aria-label", view.title);
    nodes.push(bar, pedalElement("p", "", text("keep", "Stay in P, leave the power on and do not touch the pedal.")));
    panel.replaceChildren(...nodes);
    return;
  }
  if (view.code) nodes.push(pedalElement("p", "", pedalReason(view.code)));
  if (view.kind === "done") {
    const steps = pedalElement("ol", "jetson-setup__steps");
    for (const key of ["next_power", "next_press", "next_drive"]) steps.append(pedalElement("li", "", text(key)));
    nodes.push(steps);
  }
  const off = value.image ? value.live?.off : null;  // What is normal is only known for these pedals
  if (off != null) {
    const bad = Math.abs(off) > PEDAL_OFF_LIMIT;
    nodes.push(pedalElement("p", bad ? "jetson-setup__title--error" : "", text(bad ? "sensors_bad" : "sensors_good", "Difference between the two sensors: {off}%", { off })));
  }
  if (!value.image) {
    if (view.kind !== "idle" || !value.calibration) nodes.push(pedalElement("p", "", value.known ? text("no_image", "There is no verified firmware") : pedalReason(value.ready || "unknown")));
  } else {
    nodes.push(pedalElement("p", "", text("image", "{name} firmware", { name: text(`image_${value.image.replaceAll("-", "_")}`, value.image) })));
    if (value.ready) nodes.push(pedalElement("p", "", pedalReason(value.ready)));
    const button = pedalElement("button", "btn btn--filled", text(value.record?.image === value.image ? "flash_again" : "flash", "Flash the firmware"));
    button.type = "button";
    button.disabled = Boolean(value.ready || acting);
    button.onclick = flashPedal;
    nodes.push(button);
  }
  const kept = value.calibration?.kept || [];
  if (kept.length) {
    const list = pedalElement("ul", "pedal-cal__kept");
    for (const { name, at } of kept) {
      const item = pedalElement("li", "", "");
      const when = pedalElement("span", "", pedalDate(at));
      if (name === value.record?.kept) when.append(pedalElement("em", "", text("kept_last", "Flashed last")));   // what is on it now nobody can read
      const button = pedalElement("button", "btn", text("kept_restore", "Put back"));
      button.type = "button";
      button.disabled = Boolean(acting || value.job?.state === "running");
      button.onclick = () => restorePedalCal(name, pedalDate(at));
      item.append(when, button);
      list.append(item);
    }
    nodes.push(pedalElement("p", "", text("kept", "Firmware made for this car, kept on the comma")), list);
  }
  panel.replaceChildren(...nodes);
}

function renderPedal() {
  if (!pedalActive()) return;
  const { value, open, acting, failure } = pedal;
  const section = document.getElementById("pedalSetup");
  section.hidden = !value?.connected;
  if (section.hidden) return;
  const view = pedalView(value, failure);
  document.getElementById("pedalTitle").textContent = pedalText("title", "Comma pedal");
  document.getElementById("pedalLabel").textContent = pedalText("firmware", "Pedal firmware");
  document.getElementById("pedalSub").textContent = view.percent != null ? `${view.title} · ${view.percent}%` : view.title;
  document.getElementById("btnPedal").setAttribute("aria-expanded", String(open));
  const { calibration } = value;
  document.getElementById("pedalCalRow").hidden = !calibration;
  document.getElementById("btnPedalCal").textContent = pedalText(!calibration || calibration.step == null ? "cal_open" : calibration.step === "done" ? "cal_again" : "cal_resume");
  document.getElementById("btnPedalCal").disabled = value.job?.state === "running" && !["measure", "fitted"].includes(value.job.image);
  const panel = document.getElementById("pedalPanel");
  panel.hidden = !open;
  if (!open) return;
  // Rebuilding the panel would take the focus away from a button that is still the same.
  const signature = JSON.stringify([value.job && { ...value.job, updated: 0 }, value.record, value.image, value.known, value.ready, value.live?.off, value.calibration?.kept, value.calibration?.touched, acting, failure, typeof LANG === "string" ? LANG : ""]);
  if (panel.dataset.signature === signature) return;
  panel.dataset.signature = signature;
  renderPedalPanel(panel);
}

async function refreshPedal() {
  clearTimeout(pedal.timer);
  pedal.timer = null;
  if (!pedalActive()) return;
  if (pedal.loading) {
    pedal.again = true;
    return;
  }
  pedal.loading = true;
  let blocked = false;
  try {
    pedal.value = await getJson(PEDAL_API);
  } catch (error) {
    blocked = error.status === 403 || error.status === 404;  // Opened through a relay, or the server is from before the update
  } finally {
    pedal.loading = false;
  }
  renderPedal();
  if (blocked || !pedalActive()) return;
  if (pedal.again) {
    pedal.again = false;
    refreshPedal();
    return;
  }
  pedal.timer = setTimeout(refreshPedal, pedal.value?.job?.state === "running" ? PEDAL_BUSY_MS : pedal.open ? PEDAL_LOOK_MS : PEDAL_IDLE_MS);
}

function pedalDate(at) {
  return new Date(at * 1000).toLocaleString(typeof LANG !== "string" || LANG === "ko" ? "ko-KR" : undefined, { dateStyle: "medium", timeStyle: "short" });
}

/* What becomes of what is on the pedal, which nobody can read: only what this comma flashed can be put back. */
function pedalErased() {
  const { image, record, calibration } = pedal.value;
  if ((calibration?.kept || []).some(({ name }) => name === record?.kept)) return pedalText("confirm_kept", "What is on the pedal is erased. What this comma flashed last was made for this car and is kept: you can put it back later.");
  if (record?.state === "done" && record.image === image) return pedalText("confirm_verified", "What is on the pedal is erased. The verified firmware can be flashed again at any time.");
  return pedalText("confirm_lost", "What is on it now cannot be read, so it cannot be kept or put back from here.");
}

async function flashPedal() {
  const text = pedalText;
  const { image, csrf } = pedal.value;
  const lines = [text("confirm", "Writes the {name} firmware to the pedal.", { name: text(`image_${image.replaceAll("-", "_")}`, image) }), pedalErased(),
    text("confirm_car", "Stay in P with only the power on, engine off. The accelerator does nothing for about 20 seconds, and openpilot stops and starts again."),
    text("confirm_light", "A warning light may come on. It should go off after the power was off.")];
  if (!await appConfirm(lines.join("\n\n"), { title: text("firmware", "Pedal firmware"), confirmLabel: text("flash_yes", "Flash") })) return false;
  if (pedal.acting) return false;
  pedal.acting = true;
  pedal.failure = "";
  renderPedal();
  try {
    await requestJson(PEDAL_API, { method: "POST", headers: { "Content-Type": "application/json", "X-HL-CSRF": csrf },
      body: JSON.stringify({ action: "flash", image, confirmed: true }) });
    return true;
  } catch (error) {
    pedal.failure = error.payload?.code || "unexpected";
    return false;
  } finally {
    pedal.acting = false;
    renderPedal();
    refreshPedal();
  }
}

function togglePedal() {
  pedal.open = !pedal.open;
  if (pedal.open) pedal.failure = "";
  renderPedal();
  refreshPedal();
}

function bindPedal() {
  const row = document.getElementById("btnPedal");
  if (!row) return;
  row.onclick = togglePedal;
  window.addEventListener("carrot:pagechange", refreshPedal);
  window.addEventListener("carrot:languagechange", renderPedal);
  document.addEventListener("visibilitychange", refreshPedal);
  refreshPedal();
}

bindPedal();
