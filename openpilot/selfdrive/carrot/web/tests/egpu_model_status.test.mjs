import assert from "node:assert/strict";
import test from "node:test";
import { readFileSync } from "node:fs";
import vm from "node:vm";

import { CarrotEgpuModel, describeEgpu, describeHost } from "../src/features/tools/egpu_model.js";

function translations(language) {
  let strings;
  vm.runInNewContext(readFileSync(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8"), {
    window: { CarrotTranslations: { register(_language, translation) { strings = translation.strings; } } },
  });
  return strings;
}

function speak(t, language) {
  const saved = globalThis.getUIText;
  const strings = translations(language);
  t.after(() => { globalThis.getUIText = saved; });
  globalThis.getUIText = (key, fallback) => strings[key] || fallback;
  return strings;
}

function page(t) {
  const saved = { document: globalThis.document, window: globalThis.window };
  t.after(() => Object.assign(globalThis, saved));
  const elements = new Map();
  const make = () => ({ dataset: {}, style: {}, events: {}, hidden: false, disabled: false, value: "", options: [],
    classList: { toggle() {} }, setAttribute() {}, removeAttribute() {}, blur() {},
    replaceChildren(...rows) { this.options = rows; }, addEventListener(name, run) { this.events[name] = run; } });
  const el = (id) => { if (!elements.has(id)) elements.set(id, make()); return elements.get(id); };
  globalThis.document = { getElementById: el, createElement: make, activeElement: null };
  globalThis.window = { clearTimeout() {}, setTimeout() {} };
  return el;
}

const models = [{ id: "n16", name: "N16 Nav", noo: true, egpu_bytes: 100 }, { id: "flip", name: "Flip Flop", noo: false, egpu_bytes: 0, download_bytes: 200 * 1024 * 1024 }];
const library = { models, selected: "n16", effective: "n16", reboot_required: false };

for (const language of ["ko", "en"]) {
  test(`a blocked model says what comes next, and only offers what helps (${language})`, (t) => {
    const strings = speak(t, language);
    const hang = { available: true, state: "error", error_code: "rejected", rejection: {
      blocked: true, can_request: true, reason: "device_restart_required", phase: "boot_validation", error: "RuntimeError: Device hang detected" } };
    let view = describeEgpu(hang);
    assert.equal(view.detail, strings.egpu_model_blocked_device);
    assert.equal(view.note, "boot_validation: RuntimeError: Device hang detected");
    // The next reboot checks by itself after a hang.
    assert.deepEqual([view.reboot, view.retry, view.compile, view.diagnostics], [true, false, false, true]);

    const failed = { ...hang, rejection: { ...hang.rejection, reason: "verification_required", can_request: false } };
    view = describeEgpu(failed);
    assert.equal(view.detail, strings.egpu_model_blocked_verify);
    assert.ok(view.note.startsWith(strings.egpu_model_retry_offroad));
    assert.deepEqual([view.reboot, view.retry], [false, true]);
    view = describeEgpu({ ...failed, rejection: { ...failed.rejection, can_request: true, retry_pending: true } });
    assert.ok(view.note.startsWith(strings.egpu_model_retry_pending));
    assert.equal(view.reboot, true);
    assert.equal(describeEgpu({ ...failed, rejection: { blocked: true, reason: "diagnostics_missing" } }).detail, strings.egpu_model_blocked_missing);
    assert.deepEqual([describeEgpu({ ...hang, active: true, state: "compiled", error_code: null }).retry], [false]);
  });

  test(`USB handoff reasons are translated and keep their raw text (${language})`, (t) => {
    const strings = speak(t, language);
    for (const code of ["opt_in_missing", "opt_in_invalid", "controller", "platform", "offroad", "usb_role",
      "gadget_identity", "gadget_functions", "gadget_tree", "controller_changed", "other_owner",
      "lock_invalid", "lock_busy", "udc_attribute", "write_failed", "still_bound", "io_error", "not_root", "helper_failed"]) {
      const reason = `setup_gadget.sh failed: jetlink: [adb-handoff:${code}] observed state`;
      const view = describeHost({ label: "Jetlink", severity: "error", reason });
      assert.ok(strings[`egpu_model_handoff_${code}`]);
      assert.equal(view.detail, strings[`egpu_model_handoff_${code}`]);
      assert.ok(view.amount.includes(reason));
      assert.equal(view.state, strings.egpu_model_host_usb_error);
    }
    assert.equal(describeHost({ label: "Jetlink", severity: "error", reason: "[adb-handoff:future_code] future detail" }).detail, "[adb-handoff:future_code] future detail");
  });
}

for (const language of ["ko", "en", "zh"]) {
  test(`a Jetson that did not start and one that does not answer are told apart (${language})`, (t) => {
    const strings = speak(t, language);
    const host = { label: "Jetlink", severity: "error", reason: "HELLO timeout" };
    for (const why of ["off", "silent"]) {
      const view = describeHost({ ...host, unanswered: why });
      assert.deepEqual([view.state, view.detail, view.note, view.tone], [strings[`egpu_model_host_${why}`], "", strings[`egpu_model_host_${why}_detail`], "error"]);
      assert.match(view.note, /QSPI/);
      assert.equal(view.amount, "HELLO timeout");
      assert.equal(describeHost({ ...host, severity: "unknown", unanswered: why }).tone, "error");
    }
    const word = (key) => strings[key] || translations("en")[key];
    for (const why of [undefined, null, "", "other"]) assert.equal(describeHost({ ...host, unanswered: why }).state, word("egpu_model_host_error"));
    assert.equal(describeHost({ ...host, reason: "[adb-handoff:lock_busy] x", unanswered: "off" }).state, word("egpu_model_host_usb_error"));
  });
}

test("failures say what to do, without worker stages or exceptions", (t) => {
  const strings = speak(t, "en");
  let view = describeEgpu({ available: true, state: "waiting_for_network", error_code: "dns", detail: "Temporary failure in name resolution" });
  assert.match(view.detail, /resolve.*retry is automatic/);
  assert.deepEqual([view.tone, view.note, view.compile, view.reboot], ["running", "", false, false]);
  for (const [error_code, expected] of [["runtime", /could not start or continue/], ["pcie", /connection could not start/], ["timeout", /too long to respond/], ["usb", /Communication.*interrupted/]]) {
    view = describeEgpu({ available: true, state: "error", error_code, compiled: true, detail: "Last worker stage: load_model" });
    assert.match(view.detail, expected);
    assert.match(view.detail, /internal model is selected/);
    assert.doesNotMatch(view.detail + view.note, /load_model|worker/);
    assert.equal(view.state, strings.egpu_model_runtime_error);
    // The advice names a button that is on the card.
    assert.ok(view.note.includes(strings.reboot));
    assert.deepEqual([view.tone, view.reboot, view.compile, view.diagnostics], ["error", true, false, true]);
  }
  view = describeEgpu({ available: true, state: "error", error_code: "future_code", detail: "internal stack trace" });
  assert.match(view.detail, /screenshot/);
  assert.doesNotMatch(view.detail, /future_code|stack trace/);
  view = describeEgpu({ available: true, state: "error", error_code: "rejected", compiled: false });
  assert.deepEqual([view.compile, view.diagnostics], [false, true]);
  view = describeEgpu({ available: true, state: "recovering", compiled: true });
  assert.match(view.detail, /internal model.*three times/);
  assert.equal(describeEgpu({ available: true, state: "recovery_stopped", compiled: true }).reboot, true);
});

test("the Korean advice names the reboot button of the card", (t) => {
  const strings = speak(t, "ko");
  const view = describeEgpu({ available: true, state: "error", compiled: true, error_code: "timeout" });
  assert.equal(view.state, "사용 중단");
  assert.equal(view.detail, "eGPU 응답이 늦어 내장 모델을 선택했습니다.");
  assert.ok(view.note.includes(`'${strings.reboot}'`));
});

test("the chosen model waits for a reboot, and an installed one is not called in use", () => {
  const view = describeEgpu({ available: true, egpu_connected: true, state: "compiled", compiled: true,
    library: { ...library, selected: "flip", reboot_required: true } });
  assert.equal(view.name, "Flip Flop");
  assert.match(view.state, /reboot/i);
  assert.match(view.detail, /N16 Nav/);
  assert.equal(view.reboot, true);
  assert.match(describeEgpu({ available: true, state: "installed", compiled: true }).state, /next start/);
  assert.equal(describeEgpu({ available: true, state: "compiled", compiled: true, active: true }).state, "In use");
  assert.equal(describeEgpu({ available: true, egpu_connected: false, state: "compiled", compiled: true }).state, "Not connected");
});

test("the card shows download progress, and compiles only when it can", (t) => {
  const el = page(t);
  const status = { available: true, state: "downloading", model_id: "new-model", can_restart: false,
    downloaded_bytes: 50 * 1024 * 1024, total_bytes: 200 * 1024 * 1024, progress: 25 };
  CarrotEgpuModel.render(status);
  assert.equal(el("egpuModelState").textContent, "Downloading");
  assert.equal(el("egpuModelProgress").hidden, false);
  assert.equal(el("egpuModelProgressBar").style.width, "25%");
  assert.equal(el("egpuModelAmount").textContent, "50.0 MB / 200.0 MB · 25.0%");
  assert.equal(el("btnEgpuCompileRestart").hidden, true);
  CarrotEgpuModel.render({ ...status, state: "verifying", progress: 100 });
  assert.equal(el("egpuModelProgress").hidden, true);
  CarrotEgpuModel.render({ ...status, state: "ready", can_restart: true });
  assert.deepEqual([el("btnEgpuCompileRestart").hidden, el("btnEgpuCompileRestart").disabled], [false, false]);
  CarrotEgpuModel.render({ ...status, state: "ready", can_restart: false });
  assert.equal(el("btnEgpuCompileRestart").disabled, true);
});

test("a model is picked first and applied with a second press", async (t) => {
  const el = page(t);
  const saved = { appConfirm: globalThis.appConfirm, postJson: globalThis.postJson, getJson: globalThis.getJson, toast: globalThis.showAppToast };
  t.after(() => Object.assign(globalThis, { appConfirm: saved.appConfirm, postJson: saved.postJson, getJson: saved.getJson, showAppToast: saved.toast }));
  let status = { available: true, egpu_connected: true, state: "compiled", compiled: true, library };
  const sent = [], toasts = [];
  globalThis.getJson = async () => status;
  globalThis.showAppToast = (words) => toasts.push(words);
  globalThis.postJson = async (url, body) => { sent.push([url, body]); return { library: status.library }; };
  CarrotEgpuModel.init();
  await new Promise((resolve) => setImmediate(resolve));
  const select = el("egpuModelSelect");
  assert.deepEqual(select.options.map((row) => row.textContent), ["N16 Nav · Takes the navigation route", "Flip Flop · No navigation route"]);
  assert.equal(select.value, "n16");
  assert.equal(el("btnEgpuModelApply").hidden, true);

  select.events.change({ target: { value: "flip", blur() {} } });
  assert.equal(el("btnEgpuModelApply").hidden, false);
  assert.match(el("egpuModelState").textContent, /Flip Flop/);
  assert.match(el("egpuModelAmount").textContent, /200\.0 MB download/);
  CarrotEgpuModel.render(status);   // A poll keeps the choice
  assert.equal(select.value, "flip");
  assert.deepEqual(sent, []);

  globalThis.appConfirm = async () => false;
  await el("btnEgpuModelApply").events.click();
  assert.deepEqual(sent, []);
  globalThis.appConfirm = async () => true;
  globalThis.postJson = async () => { throw new Error("offline"); };
  await el("btnEgpuModelApply").events.click();
  assert.deepEqual(toasts, ["offline"]);
  assert.equal(el("btnEgpuModelApply").hidden, false);
  globalThis.postJson = async (url, body) => { sent.push([url, body]); status = { ...status, library: { ...library, selected: body.model, reboot_required: true } }; return { library: status.library }; };
  await el("btnEgpuModelApply").events.click();
  assert.deepEqual(sent, [["/api/egpu/model/library", { action: "select", model: "flip" }]]);
  assert.deepEqual([el("btnEgpuModelApply").hidden, el("btnEgpuModelReboot").hidden], [true, false]);
});

test("a phone brings its own model: nothing to choose, and old values disappear", (t) => {
  const el = page(t);
  const host = { label: "iOS", severity: "ok", active: true, addresses: ["192.168.0.199"], temp_c: 64.5, fresh: true, model: "N16 Nav" };
  CarrotEgpuModel.render({ available: false, jetlink: host });
  assert.equal(el("egpuModelName").textContent, "N16 Nav");
  assert.equal(el("egpuModelState").textContent, "In use · 64.5 °C");
  assert.match(el("egpuModelAmount").textContent, /192\.168\.0\.199/);
  assert.equal(el("egpuModelChange").hidden, true);
  assert.equal(el("btnEgpuCompileRestart").hidden, true);
  CarrotEgpuModel.render({ available: false, jetlink: { ...host, active: false, severity: "error", fresh: false, addresses: [], temp_c: null } });
  assert.equal(el("egpuModelName").textContent, "Checking model");
  assert.doesNotMatch(el("egpuModelState").textContent + el("egpuModelAmount").textContent, /192\.168|64\.5/);
  assert.equal(el("egpuModelCard").dataset.state, "error");
});

test("a host that gives no answer has the card, also on a comma that had an eGPU once", async (t) => {
  const strings = speak(t, "en");
  const el = page(t);
  const saved = globalThis.getJson;
  t.after(() => { globalThis.getJson = saved; });
  const jetlink = { label: "Jetlink", severity: "error", state: "connecting", reason: "", unanswered: "silent" };
  const compiled = { available: true, state: "compiled", library };
  for (const available of [false, true]) {
    CarrotEgpuModel.render({ ...compiled, available, jetlink });
    assert.equal(el("egpuModelState").textContent, strings.egpu_model_host_silent);
    assert.equal(el("egpuModelChange").hidden, true);
  }
  // One that is plugged in now keeps it, and so does the one from before when nothing is wrong.
  CarrotEgpuModel.render({ ...compiled, egpu_connected: true, jetlink });
  assert.notEqual(el("egpuModelState").textContent, strings.egpu_model_host_silent);
  CarrotEgpuModel.render({ ...compiled, jetlink: { ...jetlink, unanswered: null } });
  assert.notEqual(el("egpuModelState").textContent, strings.egpu_model_host_silent);
  // Without news nobody can say that it still does not answer.
  CarrotEgpuModel.render({ available: false, jetlink });
  globalThis.getJson = async () => { throw new Error("offline"); };
  await CarrotEgpuModel.refresh();
  assert.equal(el("egpuModelState").textContent, strings.egpu_model_host_unknown);
});
