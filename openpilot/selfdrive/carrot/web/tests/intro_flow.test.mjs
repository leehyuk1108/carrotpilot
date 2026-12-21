// First-run intro: which steps a car goes through, the log how-to wording, and
// that a non-Hyundai car never gets a Hyundai harness preset.
import assert from "node:assert/strict";
import test from "node:test";
import { readFileSync } from "node:fs";
import { dirname, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import vm from "node:vm";

const here = dirname(fileURLToPath(import.meta.url));
const introDir = resolve(here, "../src/features/intro");
const STEP_FILES = ["welcome", "restore", "car", "hda", "control", "long", "lanechange", "monitor", "navi", "mode", "legal",
  "screen", "logs", "outro"];

function loadIntro() {
  const context = vm.createContext({ navigator: { language: "ko-KR", languages: ["ko-KR"] }, console });
  context.globalThis = context;
  const run = (file) => vm.runInContext(readFileSync(resolve(introDir, file), "utf8"), context, { filename: file });
  run("i18n.js");
  run("registry.js");
  run("pager.js");
  run("mocks.js");
  run("bt_live.js");
  run("coach_logs.js");
  for (const step of STEP_FILES) run(`steps/${step}.js`);
  return context;
}

function translations(lang) {
  let pack = null;
  const context = vm.createContext({ window: { CarrotTranslations: { register: (_code, value) => { pack = value; } } } });
  vm.runInContext(readFileSync(resolve(here, `../js/translations/${lang}.js`), "utf8"), context);
  return pack.strings;
}

function flowFor(maker, device = "") {
  const ctx = loadIntro();
  ctx.CarrotIntro.ctx.maker = maker;
  ctx.CarrotIntro.ctx.device = device;
  // Array.from: the vm's arrays have another realm's prototype and deepEqual tells them apart.
  return { ids: Array.from(ctx.CarrotIntro.flow(), (s) => s.id), intro: ctx.CarrotIntro };
}

test("the entry file loads every step file the test knows", () => {
  const index = readFileSync(resolve(introDir, "index.js"), "utf8");
  for (const step of STEP_FILES) assert.match(index, new RegExp(`steps/${step}\\.js`));
  for (const file of ["pager", "mocks", "bt_live", "coach_logs"]) assert.match(index, new RegExp(`\\./${file}\\.js`));
});

test("Hyundai, Kia and Genesis go through the HDA and harness preset steps", () => {
  for (const maker of ["Hyundai", "Kia", "Genesis"]) {
    const { ids, intro } = flowFor(maker);
    assert.deepEqual(ids, ["welcome", "car", "hda", "control", "lanechange", "monitor", "navi", "mode", "legal", "screen",
      "logs", "outro"]);
    assert.equal(intro.nextAfter("car"), "hda");
    assert.equal(intro.nextAfter("hda"), "control");
    assert.equal(intro.nextAfter("control"), "lanechange");
  }
});

test("other cars skip both Hyundai-only steps and are asked about long control instead", () => {
  for (const maker of ["Chevrolet", "Cadillac", "Toyota", ""]) {
    const { ids, intro } = flowFor(maker);
    assert.deepEqual(ids, ["welcome", "car", "long", "lanechange", "monitor", "navi", "mode", "legal", "screen", "logs",
      "outro"]);
    assert.equal(intro.nextAfter("car"), "long");
    assert.equal(intro.nextAfter("long"), "lanechange");
    assert.equal(intro.nextAfter("lanechange"), "monitor");
    assert.equal(intro.nextAfter("navi"), "mode");
    assert.equal(intro.nextAfter("mode"), "legal");
    assert.equal(intro.nextAfter("legal"), "screen");
    assert.equal(intro.nextAfter("screen"), "logs");
    assert.equal(intro.nextAfter("logs"), "outro");
    assert.equal(intro.nextAfter("outro"), null);
  }
});

test("the comma 4 screen guide is left out on a comma 3, whose screen looks different", () => {
  assert.ok(flowFor("Chevrolet", "c4").ids.includes("screen"));
  // Not known yet (hardware still loading, or an old server): show it rather than hide it.
  assert.ok(flowFor("Chevrolet", "").ids.includes("screen"));
  const { ids, intro } = flowFor("Chevrolet", "c3");
  assert.ok(!ids.includes("screen"));
  assert.equal(intro.nextAfter("legal"), "logs");
});

test("every language has the same intro keys", () => {
  const { CarrotIntroI18n } = loadIntro();
  const keys = (lang) => Object.keys(CarrotIntroI18n[lang]).sort();
  assert.deepEqual(keys("en"), keys("ko"));
  assert.deepEqual(keys("zh"), keys("ko"));
  for (const lang of ["ko", "en", "zh"]) {
    const pack = CarrotIntroI18n[lang];
    assert.equal(pack.logsPages.length, 7, lang);
    assert.equal(pack.naviPages.length, 5, lang);
    assert.equal(pack.lnkTips.length, 4, lang);
    assert.equal(pack.scrPages.length, 3, lang);
    assert.equal(pack.scrLegend1.length, 5, `${lang}: one line per pin on the first picture`);
    assert.equal(pack.scrLegend2.length, 2, lang);
    assert.equal(pack.mkTags.length, 7, lang);
    for (const page of [...pack.logsPages, ...pack.naviPages, ...pack.scrPages]) {
      assert.ok(page.title && page.body, `${lang}: ${JSON.stringify(page)}`);
    }
    assert.ok(CarrotIntroI18n[lang].carAuto, lang);
  }
});

test("the log how-to names the menus exactly as the Logs page shows them", () => {
  const { CarrotIntroI18n } = loadIntro();
  for (const lang of ["ko", "en", "zh"]) {
    const ui = translations(lang);
    const text = CarrotIntroI18n[lang].logsPages.map((p) => `${p.title} ${p.body}`).join(" ").replace(/<[^>]+>/g, "");
    assert.ok(text.includes(`${ui.logs} › ${ui.logs_dashcam}`), `${lang}: Logs › Dashcam`);
    assert.ok(text.includes(ui.upload_recent_logs.replace("{count}", "5")), `${lang}: recent 5`);
    assert.ok(text.includes(ui.upload_scope_default), `${lang}: the file choice that follows`);
    assert.ok(text.includes(ui.upload_selected), `${lang}: upload selected`);
    const reasonTitle = ui.upload_reason_title.replace(/\s*[(（][^)）]*[)）]\s*$/, "");
    assert.ok(text.includes(reasonTitle), `${lang}: reason box "${reasonTitle}"`);
    assert.ok(text.includes(ui.upload_complete_count.replace("{uploaded}", "5").replace("{total}", "5")), `${lang}: done`);
  }
});

test("the log pictures carry the Logs page's own words", () => {
  const { CarrotIntroI18n } = loadIntro();
  for (const lang of ["ko", "en", "zh"]) {
    const ui = translations(lang);
    const mk = CarrotIntroI18n[lang];
    assert.deepEqual(Array.from(mk.mkTabs), [ui.home, ui.setting, ui.tools, ui.logs, ui.terminal], lang);
    assert.equal(mk.mkDashcam, ui.logs_dashcam, lang);
    assert.equal(mk.mkScreenRec, ui.logs_screenrecord, lang);
    assert.equal(mk.mkMenu, ui.logs_menu, lang);
    assert.equal(mk.mkSort, ui.logs_sort, lang);
    assert.equal(mk.mkSortAsc, ui.sort_ascending, lang);
    assert.equal(mk.mkRecent, ui.recent_log_upload, lang);
    assert.equal(mk.mkRecentN.replace("{n}", 5), ui.upload_recent_logs.replace("{count}", 5), lang);
    assert.equal(mk.mkUploadSelected, ui.upload_selected, lang);
    assert.equal(mk.mkReasonTitle, ui.upload_reason_title, lang);
    assert.deepEqual(Array.from(mk.mkTags), ["steer", "brake", "accel", "disengage", "navdy", "screen", "other"]
      .map((tag) => ui[`upload_reason_tag_${tag}`]), lang);
    assert.equal(mk.mkSend, ui.upload_send, lang);
    assert.equal(mk.mkDone, ui.upload_complete_count.replace("{uploaded}", "5").replace("{total}", "5"), lang);
  }
});

test("every guide page has a picture, and every page a step draws exists", () => {
  const ctx = loadIntro();
  for (const lang of ["ko", "en", "zh"]) {
    ctx.CarrotIntro.ctx.lang = lang;
    const pack = ctx.CarrotIntroI18n[lang];
    assert.equal(ctx.CarrotIntroMocks.count.logs, pack.logsPages.length);
    // Bluetooth pages 1, 3 and 4 are done for real (bt_live.js); the permission and reboot pages keep a picture.
    assert.equal(ctx.CarrotIntroMocks.count.navi, 2);
    for (let i = 0; i < pack.logsPages.length; i += 1) assert.match(ctx.CarrotIntroMocks.logs(i), /class="im/);
    for (let i = 0; i < ctx.CarrotIntroMocks.count.navi; i += 1) assert.match(ctx.CarrotIntroMocks.navi(i), /class="im/);
  }
});

async function finishOutro({ maker, preset = null, restored = false, long = null, laneChange = null, settingsMode = null,
  monitor = null, navi = null, reboot = false, rebootFails = false, logsCoach = false, naviWritten = false, naviLater = false }) {
  const ctx = loadIntro();
  const calls = [];
  const clicks = {};
  const button = (name) => ({ disabled: false, addEventListener: (_type, fn) => { clicks[name] = fn; } });
  const buttons = { "[data-done]": button("done"), "[data-done-reboot]": { ...button("reboot"), remove: () => calls.push(["removeReboot"]) } };
  ctx.CarrotIntroApi = {
    applyCluster: async () => { calls.push(["applyCluster"]); return { ok: true }; },
    setNaviBluetooth: async () => { calls.push(["setNaviBluetooth"]); return { ok: true }; },
    reboot: async () => { calls.push(["reboot"]); return { ok: true }; },
    applyPreset: async (name) => { calls.push(["applyPreset", name]); return { ok: true }; },
    setLong: async (on) => { calls.push(["setLong", on]); return { ok: true }; },
    setLaneChange: async (value) => { calls.push(["setLaneChange", value]); return { ok: true }; },
    setSettingsMode: async (mode) => { calls.push(["setSettingsMode", mode]); return { ok: true }; },
    complete: async (reason) => { calls.push(["complete", reason]); return { ok: true }; },
  };
  ctx.CarrotIntroShell = { finish: () => calls.push(["finish"]), error: (msg) => calls.push(["error", msg]) };
  if (rebootFails) ctx.CarrotIntroApi.reboot = async () => { calls.push(["reboot"]); throw new Error("engaged"); };
  ctx.console = { error() {} };
  Object.assign(ctx.CarrotIntro.ctx, { maker, preset, restored, long, laneChange, settingsMode, monitor, navi, logsCoach,
    naviWritten, naviLater });
  const el = { innerHTML: "", querySelector: (sel) => buttons[sel] };
  ctx.CarrotIntro.get("outro").render(el);
  assert.equal(el.innerHTML.includes("data-done-reboot"), "reboot" in clicks, "reboot button drawn iff wired");
  if (reboot) {
    assert.ok(clicks.reboot, "a reboot button is offered");
    await clicks.reboot();
  } else {
    await clicks.done();
  }
  return { calls: JSON.parse(JSON.stringify(calls)), html: el.innerHTML, offered: "reboot" in clicks,
    outRebootFailed: ctx.CarrotIntro.t("outRebootFailed"), rebooting: ctx.CarrotIntro.ctx.rebooting,
    t: (key) => ctx.CarrotIntro.t(key) };
}

const outroCalls = async (args) => (await finishOutro(args)).calls;

test("finishing applies the chosen preset only on a Hyundai/Kia/Genesis car", async () => {
  assert.deepEqual(await outroCalls({ maker: "Hyundai", preset: "camera_long" }),
    [["applyPreset", "camera_long"], ["complete", "user_finished"], ["finish"]]);
  // A preset left over from going back and picking a GM car must not be written to it.
  assert.deepEqual(await outroCalls({ maker: "Chevrolet", preset: "stock" }),
    [["complete", "user_finished"], ["finish"]]);
  assert.deepEqual(await outroCalls({ maker: "Hyundai", preset: "stock", restored: true }),
    [["complete", "restored_file"], ["finish"]]);
});

test("finishing writes the basic setup answers, and nothing for a step that was skipped", async () => {
  assert.deepEqual(await outroCalls({ maker: "Chevrolet", long: true, laneChange: 1, settingsMode: "expert" }),
    [["setLong", true], ["setLaneChange", 1], ["setSettingsMode", "expert"], ["complete", "user_finished"], ["finish"]]);
  // Skipped (null) answers are not written: the device keeps what it has.
  assert.deepEqual(await outroCalls({ maker: "Chevrolet" }), [["complete", "user_finished"], ["finish"]]);
  // "Off" is an answer, not a skip.
  assert.deepEqual(await outroCalls({ maker: "Toyota", long: false, laneChange: -1 }),
    [["setLong", false], ["setLaneChange", -1], ["complete", "user_finished"], ["finish"]]);
  // Long control left over from going back and picking a Hyundai car is not written: its preset decides long.
  assert.deepEqual(await outroCalls({ maker: "Hyundai", preset: "stock", long: true, laneChange: 0 }),
    [["applyPreset", "stock"], ["setLaneChange", 0], ["complete", "user_finished"], ["finish"]]);
  // A restored backup already holds the car settings; only the web view choice can still apply.
  assert.deepEqual(await outroCalls({ maker: "Chevrolet", restored: true, long: true, laneChange: 1, settingsMode: "beginner" }),
    [["setSettingsMode", "beginner"], ["complete", "restored_file"], ["finish"]]);
});

test("finishing turns the outside monitor on as the custom cluster and moves navigation to Bluetooth", async () => {
  assert.deepEqual(await outroCalls({ maker: "Chevrolet", monitor: true }),
    [["applyCluster"], ["complete", "user_finished"], ["finish"]]);
  // "Don't use it" (false) and "not found" (null) both leave the monitor settings alone.
  assert.deepEqual(await outroCalls({ maker: "Chevrolet", monitor: false }), [["complete", "user_finished"], ["finish"]]);
  assert.deepEqual(await outroCalls({ maker: "Chevrolet", navi: "bt" }),
    [["setNaviBluetooth"], ["complete", "user_finished"], ["finish"]]);
  // A restored backup already says where navigation comes from and how the monitor looks.
  assert.deepEqual(await outroCalls({ maker: "Chevrolet", restored: true, monitor: true, navi: "bt" }),
    [["complete", "restored_file"], ["finish"]]);
});

test("Bluetooth navigation offers save and reboot, which reboots only after everything is written", async () => {
  const plain = await finishOutro({ maker: "Chevrolet" });
  assert.equal(plain.offered, false, "nothing needs a reboot");
  const bt = await finishOutro({ maker: "Chevrolet", monitor: true, navi: "bt", reboot: true });
  assert.deepEqual(bt.calls, [["applyCluster"], ["setNaviBluetooth"], ["complete", "user_finished"], ["reboot"], ["finish"]]);
  // A refused reboot (engaged) says so and takes the button away; Start still lets the user in, settings saved.
  const refused = await finishOutro({ maker: "Chevrolet", navi: "bt", reboot: true, rebootFails: true });
  assert.deepEqual(refused.calls, [["setNaviBluetooth"], ["complete", "user_finished"], ["reboot"], ["removeReboot"],
    ["error", refused.outRebootFailed]]);
  // Plain "Start" with Bluetooth chosen does not reboot.
  assert.deepEqual((await finishOutro({ maker: "Chevrolet", navi: "bt" })).calls.some(([name]) => name === "reboot"), false);
});

function fakeElement() {
  const listeners = {};
  const children = [];
  return {
    children, listeners, dataset: {}, classList: { add() {}, remove() {}, toggle() {} },
    hidden: false, innerHTML: "", textContent: "", style: { setProperty() {} },
    appendChild(child) { children.push(child); return child; },
    setAttribute() {}, addEventListener(type, fn) { listeners[type] = fn; },
    querySelector() { return null; }, querySelectorAll() { return []; },
    animate() { return { finished: Promise.resolve() }; }, remove() {},
  };
}

function loadShell(maker) {
  const ctx = loadIntro();
  const made = [];
  const deck = fakeElement();
  ctx.document = {
    getElementById: (id) => (id === "introDeck" ? Object.assign(deck, { hidden: true }) : fakeElement()),
    createElement: () => { const el = fakeElement(); made.push(el); return el; },
    addEventListener() {},
    body: { dataset: {} },
    documentElement: { lang: "ko" },
  };
  ctx.setTimeout = (fn) => fn();
  vm.runInContext(readFileSync(resolve(introDir, "shell.js"), "utf8"), ctx, { filename: "shell.js" });
  ctx.CarrotIntro.ctx.maker = maker;
  return { ctx, made };
}

test("only the basic setup steps are skippable, and the skip target is always on the way", () => {
  const { ctx } = loadShell("Chevrolet");
  const skippable = ctx.CarrotIntro.flow().filter((s) => s.skippable).map((s) => s.id);
  assert.deepEqual(Array.from(skippable), ["car", "long", "lanechange", "monitor", "navi", "mode"]);
  for (const id of ["welcome", "legal", "screen", "logs", "outro"]) assert.ok(!ctx.CarrotIntro.get(id).skippable, id);
  assert.equal(ctx.CarrotIntro.SKIP_TARGET, "legal");
  assert.equal(ctx.CarrotIntro.flow().some((s) => s.id === ctx.CarrotIntro.SKIP_TARGET), true);
});

test("the skip button is drawn on a basic setup step and goes to the legal notice", async () => {
  const { ctx, made } = loadShell("Chevrolet");
  // Draw the long-control step directly: the shell builds a pane, a column, a back button and the skip button.
  ctx.CarrotIntro.get("welcome").render = (el) => { el.innerHTML = "<p>welcome</p>"; };
  ctx.CarrotIntro.get("long").render = (el) => { el.innerHTML = "<p>long</p>"; };
  ctx.CarrotIntro.get("legal").render = (el) => { el.innerHTML = "<p>legal</p>"; };
  ctx.CarrotIntroShell.open({ preview: true });
  ctx.CarrotIntroShell.goTo("long");
  await new Promise((r) => setImmediate(r));
  const skip = made.find((el) => el.className === "intro-bar__skip intro-skip");
  assert.ok(skip, "skip button");
  assert.equal(skip.textContent, ctx.CarrotIntroI18n.ko.skipSetupShort);
  assert.equal(skip.title, ctx.CarrotIntroI18n.ko.skipSetup, "the full meaning stays on the button");
  const before = made.length;
  skip.listeners.click();
  await new Promise((r) => setImmediate(r));
  const panes = made.slice(before).filter((el) => el.className === "intro-pane");
  assert.equal(panes.at(-1)?.dataset.introStep, "legal");
  assert.equal(made.slice(before).some((el) => el.className === "intro-bar__skip intro-skip"), false, "no skip on legal");
});

async function renderMonitor(hardware) {
  const ctx = loadIntro();
  const picks = [];
  const host = { innerHTML: "", querySelector: () => null, querySelectorAll: () => [] };
  const options = [];
  host.querySelectorAll = (sel) => {
    if (sel !== "[data-mon]") return [];
    options.length = 0;
    for (const value of ["1", "0"]) {
      const opt = { dataset: { mon: value }, addEventListener: (_t, fn) => { opt.click = fn; } };
      options.push(opt);
    }
    return options;
  };
  host.querySelector = (sel) => ({ addEventListener() {}, textContent: "", sel });
  ctx.CarrotIntroApi = { hardware: async () => { if (hardware instanceof Error) throw hardware; return hardware; } };
  ctx.CarrotIntroShell = { pick: (_opt, next) => picks.push(next), goTo: (next) => picks.push(next) };
  ctx.CarrotIntro.ctx.maker = "Chevrolet";
  ctx.CarrotIntro.ctx.monitor = "stale";
  ctx.CarrotIntro.get("monitor").render({ innerHTML: "", querySelector: () => host });
  await new Promise((r) => setImmediate(r));
  return { ctx, host, options, picks };
}

test("a TURZX 9.2 on the comma is offered as the custom cluster, and the answer is kept", async () => {
  const found = await renderMonitor({ device: "c4", monitor: { found: true, model: "TURZX 9.2", supported: true } });
  assert.match(found.host.innerHTML, /TURZX 9\.2/);
  assert.equal(found.options.length, 2);
  assert.equal(found.ctx.CarrotIntro.ctx.device, "c4");
  found.options[0].click();
  assert.equal(found.ctx.CarrotIntro.ctx.monitor, true);
  assert.deepEqual(found.picks, ["navi"]);
  found.options[1].click();
  assert.equal(found.ctx.CarrotIntro.ctx.monitor, false);
});

test("no monitor, an unsupported one, or a failed check leaves the monitor settings alone", async () => {
  const none = await renderMonitor({ device: "c4", monitor: { found: false, model: "", supported: false } });
  assert.equal(none.ctx.CarrotIntro.ctx.monitor, null);
  assert.ok(none.host.innerHTML.includes(none.ctx.CarrotIntro.t("monNone").split("\n")[0]));
  const big = await renderMonitor({ device: "c4", monitor: { found: true, model: "TURZX 12.3", supported: false } });
  assert.equal(big.ctx.CarrotIntro.ctx.monitor, null);
  assert.match(big.host.innerHTML, /TURZX 12\.3/);
  assert.equal(big.options.length, 0);
  const failed = await renderMonitor(new Error("HTTP 404"));
  assert.equal(failed.ctx.CarrotIntro.ctx.monitor, null);
  assert.ok(failed.host.innerHTML.includes(failed.ctx.CarrotIntro.t("monError").split("\n")[0]));
  // An old server without the hardware route: the device stays unknown, so the C4 screen guide still shows.
  assert.ok(Array.from(failed.ctx.CarrotIntro.flow(), (s) => s.id).includes("screen"));
});

/* ── Doing it for real (2026-12-21): Bluetooth pairing and link, and the log-sending walk-through ── */

const PHONE = { address: "AA:BB:CC:00:11:22", name: "Galaxy Fold7", paired: true, bonded: true, phone: true,
  uuids: ["1992b7d7-c9b9-4f4f-aa7f-9fe33d95851e"] };
const btState = (over = {}) => ({
  available: true, radioEnabled: true, visible: 0, adapters: [{ name: "comma-2f81e08" }],
  pair: null, prompt: null, devices: [], runtime: { stationary: true }, navdy: {}, ...over,
});

test("the pairing page shows one thing to do, read from the comma's real Bluetooth state", () => {
  const { CarrotIntroBt: bt } = loadIntro();
  const remote = Object.assign(new Error("not_available_remotely"), { status: 403 });
  assert.equal(bt.pairView(null, { error: remote }).kind, "remote");
  assert.equal(bt.pairView(null).kind, "loading");
  assert.equal(bt.pairView(btState({ available: false })).kind, "unavailable");
  assert.equal(bt.pairView(btState({ radioEnabled: false })).kind, "radioOff");
  assert.equal(bt.pairView(btState()).kind, "ready");
  const visible = bt.pairView(btState({ visible: 95 }));
  assert.equal(visible.kind, "visible");
  assert.equal(visible.left, 95);
  assert.equal(visible.adapter, "comma-2f81e08");
  // A code on screen comes first, whatever else is true.
  const prompt = { id: "7", kind: "RequestConfirmation", value: "123456" };
  assert.equal(bt.pairView(btState({ prompt, devices: [PHONE] })).kind, "prompt");
  assert.equal(bt.pairView(btState({ pair: { state: "pairing" } })).kind, "pairing");
  // Headphones are not a navigation phone.
  const headset = { address: "11:22:33:44:55:66", name: "Buds", paired: true, bonded: true, phone: false };
  assert.equal(bt.pairView(btState({ devices: [headset] })).kind, "ready");
  assert.equal(bt.pairView(btState({ devices: [PHONE] })).kind, "paired");
  assert.equal(bt.pairView(btState({ devices: [PHONE], runtime: { stationary: false } })).moving, true);
});

test("adding a phone succeeds only when a new phone appears, and says why it failed", () => {
  const { CarrotIntroBt: bt } = loadIntro();
  const before = new Set([PHONE.address]);
  assert.equal(bt.pairView(btState({ devices: [PHONE], visible: 50 }), { adding: before }).kind, "visible");
  const second = { ...PHONE, address: "AA:BB:CC:00:11:33", name: "Tab S9" };
  const ok = bt.pairView(btState({ devices: [PHONE, second], visible: 40 }), { adding: before });
  assert.equal(ok.kind, "success");
  assert.equal(ok.phone.name, "Tab S9");
  assert.equal(bt.pairView(btState({ devices: [PHONE], pair: { state: "error", unbonded: true } }), { adding: before }).kind,
    "failed");
  assert.equal(bt.pairView(btState({ devices: [PHONE] }), { adding: before }).kind, "ready", "window closed: allow again");
});

test("the link page waits for the bridge to reach the phone and explains what is missing", () => {
  const { CarrotIntroBt: bt } = loadIntro();
  assert.equal(bt.linkView(btState()).kind, "noPhone");
  const link = (phoneLink, extra = {}) => btState({ devices: [PHONE], navdy: { phoneDirect: true, phoneLink, ...extra } });
  const waiting = bt.linkView(link({ state: "sdp", connected: false, reason: "Navdy phone service not advertised" }), { waited: 5 });
  assert.equal(waiting.kind, "waiting");
  assert.equal(waiting.name, "Galaxy Fold7");
  assert.equal(waiting.hint, "lnkNotAdvertised");
  assert.equal(waiting.slow, false);
  assert.equal(bt.linkView(link({ connected: false, reason: "ambiguous_phone" })).hint, "lnkAmbiguous");
  assert.equal(bt.linkView(link({ connected: false, reason: "phone_link_silent" })).hint, "lnkDropped");
  assert.equal(bt.linkView(link({ connected: false }), { waited: bt.SLOW_LINK_S }).slow, true);
  const up = bt.linkView(link({ state: "connected", connected: true, peer: "aa:bb:cc:00:11:22" }, { restartPending: true }));
  assert.equal(up.kind, "connected");
  assert.equal(up.name, "Galaxy Fold7");
  assert.equal(up.restartPending, true);
});

function spyPager(ctx) {
  const mounts = [];
  ctx.CarrotIntroPager = {
    mount: (host, opts) => {
      const pager = { opts, destroyed: 0, onBack: () => false, destroy() { this.destroyed += 1; } };
      mounts.push(pager);
      return pager;
    },
  };
  return mounts;
}

function optionHost(attr) {
  const host = { innerHTML: "", options: [] };
  host.querySelector = () => ({ innerHTML: "" });
  host.querySelectorAll = (sel) => {
    if (sel !== `[data-${attr}]`) return [];
    const key = attr.replace(/-(\w)/g, (_m, c) => c.toUpperCase());
    host.options = [...host.innerHTML.matchAll(new RegExp(`data-${attr}="(\\w+)"`, "g"))].map(([, value]) => {
      const opt = { dataset: { [key]: value }, addEventListener: (_t, fn) => { opt.click = fn; } };
      return opt;
    });
    return host.options;
  };
  return host;
}

test("the Bluetooth guide pairs and links for real, and only lets the user on once it worked", () => {
  const ctx = loadIntro();
  const mounts = spyPager(ctx);
  ctx.CarrotIntro.ctx.navi = "bt";
  const host = optionHost("navi");
  const result = ctx.CarrotIntro.get("navi").render({ innerHTML: "", querySelector: () => host });
  const { pages } = mounts[0].opts;
  assert.equal(pages.length, 5);
  assert.equal(pages[0].live, ctx.CarrotIntroBt.install, "the apps come from a QR or a link");
  assert.equal(pages[2].live, ctx.CarrotIntroBt.pairing);
  assert.equal(pages[3].live, ctx.CarrotIntroBt.link);
  for (const page of [pages[2], pages[3]]) {
    assert.equal(page.gate, true, "Next waits for the real thing");
    assert.equal(page.visual, undefined);
  }
  for (const page of pages.slice(0, 4)) {
    assert.equal(page.skipLabel, ctx.CarrotIntro.t("naviLaterBtn"), "every page until it works offers Later");
    assert.equal(typeof page.skip, "function");
  }
  assert.equal(pages[4].skipLabel, undefined);
  assert.ok(pages[1].visual && pages[4].visual);
  // Leaving the step stops the polling and closes the find-me window (pager.destroy → live cleanup).
  result.cleanup();
  assert.equal(mounts[0].destroyed, 1);
});

test("turning back to 'Not now' puts the navigation input back the way it was", () => {
  for (const [before, expected] of [[0, [["setNaviSource", 0]]], [2, []], [null, []]]) {
    const ctx = loadIntro();
    spyPager(ctx);
    const calls = [];
    ctx.CarrotIntroApi = { setNaviSource: async (v) => { calls.push(["setNaviSource", v]); } };
    ctx.CarrotIntroShell = { pick: (_opt, next) => calls.push(["pick", next]) };
    Object.assign(ctx.CarrotIntro.ctx, { maker: "Chevrolet", navi: "bt", naviWritten: true, naviSourceBefore: before });
    const host = optionHost("navi");
    const step = ctx.CarrotIntro.get("navi").render({ innerHTML: "", querySelector: () => host });
    step.onBack();   // first guide page → back to the choice
    host.options.find((o) => o.dataset.navi === "later").click();
    assert.deepEqual(JSON.parse(JSON.stringify(calls)), [...expected, ["pick", "mode"]], `before=${before}`);
    assert.equal(ctx.CarrotIntro.ctx.navi, null);
    assert.equal(ctx.CarrotIntro.ctx.naviWritten, false);
  }
});

test("Later leaves the Bluetooth guide from any page, writes nothing and puts a changed input back", () => {
  for (const [written, before, expected] of [[false, null, []], [true, 0, [["setNaviSource", 0]]], [true, 2, []]]) {
    const ctx = loadIntro();
    const mounts = spyPager(ctx);
    const calls = [];
    ctx.CarrotIntroApi = { setNaviSource: async (v) => { calls.push(["setNaviSource", v]); } };
    ctx.CarrotIntroShell = { goTo: (id) => calls.push(["goTo", id]) };
    Object.assign(ctx.CarrotIntro.ctx, { maker: "Chevrolet", navi: "bt", naviWritten: written, naviSourceBefore: before });
    const host = optionHost("navi");
    ctx.CarrotIntro.get("navi").render({ innerHTML: "", querySelector: () => host });
    mounts[0].opts.pages[written ? 3 : 0].skip();
    assert.deepEqual(JSON.parse(JSON.stringify(calls)), [...expected, ["goTo", "mode"]], `written=${written} before=${before}`);
    assert.equal(ctx.CarrotIntro.ctx.navi, null, "the end writes no navigation input");
    assert.equal(ctx.CarrotIntro.ctx.naviLater, true);
    assert.equal(mounts[0].destroyed, 1, "polling stops");
  }
});

test("the install page links to the Bluetooth apps in the app drawer and copies the link", async () => {
  const ctx = loadIntro();
  assert.equal(ctx.CarrotIntroBt.APPS_URL, "https://apps.hyuklee.cc/#carrot-navi-bt");
  let copyClick = null;
  const note = { innerHTML: "" };
  const copyBtn = { textContent: "", addEventListener: (_t, fn) => { copyClick = fn; } };
  const slot = { innerHTML: "", querySelector: (sel) => (sel === "[data-get-copy]" ? copyBtn : sel === "[data-get-note]" ? note : null) };
  ctx.navigator = { clipboard: { writeText: async (text) => { ctx.copied = text; } } };
  ctx.isSecureContext = true;
  ctx.setTimeout = () => 1;
  ctx.clearTimeout = () => {};
  const stop = ctx.CarrotIntroBt.install(slot);
  assert.match(slot.innerHTML, /href="https:\/\/apps\.hyuklee\.cc\/#carrot-navi-bt"[^>]*target="_blank"/);
  assert.ok(slot.innerHTML.includes(ctx.CarrotIntro.t("getCopy")));
  assert.ok(slot.innerHTML.includes(ctx.CarrotIntro.t("getNoQr")), "no QR library in node: the address is still there");
  await copyClick();
  assert.equal(ctx.copied, ctx.CarrotIntroBt.APPS_URL);
  assert.equal(copyBtn.textContent, ctx.CarrotIntro.t("getCopied"));
  assert.equal(note.innerHTML, ctx.CarrotIntro.t("getCopiedNote"));
  stop();
});

test("the QR on the install page encodes the app drawer link", () => {
  const ctx = loadIntro();
  vm.runInContext(readFileSync(resolve(here, "../js/vendor/qrcode-generator.js"), "utf8"), ctx);
  const slot = { innerHTML: "", querySelector: () => null };
  ctx.CarrotIntroBt.install(slot);
  assert.match(slot.innerHTML, /class="intro-get__qr"[^>]*><svg/);
  assert.ok(slot.innerHTML.includes(ctx.CarrotIntro.t("getScan")));
});

test("after Later the last screen says how to set Bluetooth navigation up afterwards, and writes nothing", async () => {
  const later = await finishOutro({ maker: "Chevrolet", naviLater: true });
  assert.ok(later.html.includes(later.t("outNaviLaterNote")));
  assert.equal(later.offered, false, "no reboot needed");
  assert.deepEqual(later.calls, [["complete", "user_finished"], ["finish"]]);
  const plain = await finishOutro({ maker: "Chevrolet" });
  assert.ok(!plain.html.includes(plain.t("outNaviLaterNote")));
});

function liveSlot() {
  return { innerHTML: "", querySelector: () => null, querySelectorAll: () => [] };
}

test("the link page switches the navigation input to Bluetooth once, remembering the old value", async () => {
  for (const [preview, before, writes] of [[false, 0, [2]], [false, 2, []], [true, 0, []]]) {
    const ctx = loadIntro();
    const set = [];
    ctx.setTimeout = () => 0;
    ctx.clearTimeout = () => {};
    ctx.CarrotIntroApi = {
      bluetooth: async () => btState({ devices: [PHONE], navdy: { phoneLink: { connected: false } } }),
      readNaviSource: async () => before,
      setNaviSource: async (v) => { set.push(v); },
    };
    ctx.CarrotIntro.ctx.preview = preview;
    const ready = [];
    const stop = ctx.CarrotIntroBt.link(liveSlot(), { ready: (on) => ready.push(on) });
    await new Promise((r) => setImmediate(r));
    assert.deepEqual(set, writes, `preview=${preview} before=${before}`);
    assert.equal(ctx.CarrotIntro.ctx.naviWritten, !preview);
    if (!preview) assert.equal(ctx.CarrotIntro.ctx.naviSourceBefore, before);
    assert.equal(ready.at(-1), false, "not linked yet");
    stop();
  }
});

test("the pairing page answers the comma's code prompt and opens Next once a phone is paired", async () => {
  const ctx = loadIntro();
  ctx.setTimeout = () => 0;
  ctx.clearTimeout = () => {};
  const calls = [];
  let state = btState({ prompt: { id: "9", kind: "RequestConfirmation", value: "654321", name: "Galaxy Fold7" } });
  ctx.CarrotIntroApi = {
    bluetooth: async () => state,
    bluetoothAction: async (op, data) => { calls.push([op, data]); return { ok: true }; },
  };
  const buttons = [];
  const slot = {
    innerHTML: "", querySelector: () => null,
    querySelectorAll: () => {
      buttons.length = 0;
      for (const [, act] of slot.innerHTML.matchAll(/data-bt-act="(\w+)"/g)) {
        const b = { dataset: { btAct: act }, addEventListener: (_t, fn) => { b.click = fn; } };
        buttons.push(b);
      }
      return buttons;
    },
  };
  const ready = [];
  const stop = ctx.CarrotIntroBt.pairing(slot, { ready: (on) => ready.push(on) });
  await new Promise((r) => setImmediate(r));
  assert.match(slot.innerHTML, /654321/);
  assert.equal(ready.at(-1), false);
  buttons.find((b) => b.dataset.btAct === "confirm").click();
  await new Promise((r) => setImmediate(r));
  assert.deepEqual(JSON.parse(JSON.stringify(calls)), [["answer", { id: "9", value: true }]]);
  state = btState({ devices: [PHONE] });
  stop();
  const ready2 = [];
  const stop2 = ctx.CarrotIntroBt.pairing(slot, { ready: (on) => ready2.push(on) });
  await new Promise((r) => setImmediate(r));
  assert.equal(ready2.at(-1), true, "a paired phone opens Next");
  stop2();
});

test("the pager locks a live page's Next until it reports success, and stops it on leaving", () => {
  const ctx = loadIntro();
  const made = {};
  const host = {
    set innerHTML(html) { this.html = html; for (const k of Object.keys(made)) delete made[k]; },
    get innerHTML() { return this.html; },
    querySelector(sel) {
      const attr = sel.slice(1, -1);
      if (!this.html.includes(attr)) return null;
      made[attr] ||= { disabled: new RegExp(`${attr} disabled`).test(this.html), addEventListener: (_t, fn) => { made[attr].click = fn; } };
      return made[attr];
    },
  };
  let cleaned = 0;
  let skipped = 0;
  let ctl = null;
  const pager = ctx.CarrotIntroPager.mount(host, {
    pages: [{ title: "a", body: "b", live: (_slot, c) => { ctl = c; return () => { cleaned += 1; }; }, gate: true, skipLabel: "skip" },
      { title: "c", body: "d", skipLabel: "later", skip: () => { skipped += 1; } }],
    doneLabel: "done",
    onDone() {},
  });
  assert.equal(made["data-pager-next"].disabled, true);
  ctl.ready(true);
  assert.equal(made["data-pager-next"].disabled, false);
  made["data-pager-skip"].click();
  assert.equal(cleaned, 1, "moving on stops the live page");
  assert.equal(pager.index, 1);
  assert.ok(made["data-pager-skip"], "a page that is not gated can still offer its own way out");
  made["data-pager-skip"].click();
  assert.equal(skipped, 1, "a page's own skip runs instead of turning the page");
  assert.equal(pager.index, 1);
  pager.onBack();
  pager.destroy();
  assert.equal(cleaned, 2);
});

test("the log walk-through reads the step from the screen, so cancelling a window lands on the right step", () => {
  const { CarrotLogsCoach: coach } = loadIntro();
  const step = (snap, memo) => coach.coachStep({ page: "logs", tab: "dashcam", dialog: "", ...snap }, memo);
  assert.equal(step({ page: "carrot" }), "nav");
  assert.equal(step({ tab: "screen" }), "tab");
  assert.equal(step({}), "menu");
  assert.equal(step({ dialog: "menu" }), "recent");
  assert.equal(step({ dialog: "scope" }), "scope");
  assert.equal(step({ dialog: "confirm" }), "confirm");
  assert.equal(step({ dialog: "progress" }), "progress");
  assert.equal(step({ dialog: "result" }), "result");
  assert.equal(step({ dialog: "other" }), "other");
  assert.equal(step({}, { sawResult: true }), "done");
  const names = { menu: "로그 메뉴", upload: "로그 전송", result: "로그 전송 결과" };
  const kind = (over) => coach.dialogKind({ open: true, title: "", choices: false, progress: false, ...over }, names);
  assert.equal(coach.dialogKind({ open: false }, names), "");
  assert.equal(kind({ title: "로그 메뉴", choices: true }), "menu");
  // The file choice and the confirm share a title; only the first lists choices.
  assert.equal(kind({ title: "로그 전송", choices: true }), "scope");
  assert.equal(kind({ title: "로그 전송" }), "confirm");
  assert.equal(kind({ title: "로그 전송 중", progress: true }), "progress");
  assert.equal(kind({ title: "로그 전송 결과", choices: false }), "result");
  assert.equal(kind({ title: "주행 1분" }), "other");
});

test("the walk-through names the Logs page's own buttons and the menu entry that brings it back", () => {
  const { CarrotIntroI18n } = loadIntro();
  for (const lang of ["ko", "en", "zh"]) {
    const ui = translations(lang);
    const pack = CarrotIntroI18n[lang];
    assert.ok(ui.logs_coach_start, `${lang}: Logs menu entry`);
    for (const key of ["logsTryNone", "logsSkipD", "coachEmpty", "coachDone"]) {
      assert.ok(pack[key].replace(/<[^>]+>/g, "").includes(ui.logs_coach_start), `${lang}.${key}`);
    }
    for (const [key, slot] of [["coachNav", "{logs}"], ["coachTab", "{dashcam}"], ["coachRecent", "{label}"],
      ["coachScope", "{label}"], ["coachConfirm", "{send}"], ["coachConfirm", "{reason}"], ["coachResult", "{close}"]]) {
      assert.ok(pack[key].includes(slot), `${lang}.${key} takes ${slot} from the real screen`);
    }
  }
  const runtime = readFileSync(resolve(here, "../src/features/logs/runtime.js"), "utf8");
  assert.match(runtime, /logs_coach_start/);
  assert.match(runtime, /CarrotLogsCoach\?\.start\(\)/);
  const navigation = readFileSync(resolve(here, "../js/shared/ui/navigation.js"), "utf8");
  assert.match(navigation, /CarrotLogsCoach\?\.resumePending/);
});

async function renderLogs(response) {
  const ctx = loadIntro();
  const mounts = spyPager(ctx);
  const picks = [];
  ctx.CarrotIntroShell = { pick: (_opt, next) => picks.push(next), goTo: (next) => picks.push(next) };
  ctx.fetch = async () => (response instanceof Error ? Promise.reject(response) : { ok: true, json: async () => response });
  ctx.CarrotIntro.get("logs").render({ innerHTML: "", querySelector: () => ({}) });
  const choosePage = mounts[0].opts.pages[2];
  const slot = optionHost("logs-try");
  choosePage.live(slot, { ready() {} });
  await new Promise((r) => setImmediate(r));
  return { ctx, mounts, picks, slot, choosePage };
}

test("the log step offers the real walk-through when there are drives to send, pictures when there are none", async () => {
  const has = await renderLogs({ segments: [{ route: "r", segment: 1 }] });
  assert.equal(has.choosePage.noCta, true);
  assert.deepEqual(has.slot.options.map((o) => o.dataset.logsTry), ["together", "pictures"]);
  has.slot.options[0].click();
  assert.equal(has.ctx.CarrotIntro.ctx.logsCoach, true);
  assert.deepEqual(has.picks, ["outro"]);

  const none = await renderLogs({ segments: [] });
  assert.deepEqual(none.slot.options.map((o) => o.dataset.logsTry), ["pictures", "skip"]);
  none.slot.options[0].click();
  assert.equal(none.ctx.CarrotIntro.ctx.logsCoach, false);
  assert.equal(none.mounts.length, 2, "the picture pages");
  assert.equal(none.mounts[1].opts.pages.length, 5);

  // Could not tell (remote, old server): offer the walk-through anyway; the app says if nothing is there.
  const unknown = await renderLogs(new Error("HTTP 404"));
  assert.deepEqual(unknown.slot.options.map((o) => o.dataset.logsTry), ["together", "pictures"]);
});

test("finishing starts the log walk-through, or keeps it for after the reboot", async () => {
  const plain = await finishOutro({ maker: "Chevrolet" });
  assert.ok(!plain.html.includes("intro-notes"));
  const coached = await finishOutro({ maker: "Chevrolet", logsCoach: true, navi: "bt", naviWritten: true, reboot: true });
  assert.ok(coached.html.includes(coached.t("outLogsNote")));
  assert.ok(coached.html.includes(coached.t("outNaviLinkedNote")));
  assert.equal(coached.rebooting, true, "the walk-through waits for the reboot");
  for (const [rebooting, preview, expected] of [[false, false, ["start", false]], [true, false, ["queue"]], [false, true, ["start", true]]]) {
    const { ctx } = loadShell("Chevrolet");
    const calls = [];
    ctx.CarrotLogsCoach = { start: (o) => calls.push(["start", o?.preview === true]), queue: () => calls.push(["queue"]) };
    ctx.console = { error() {} };
    ctx.CarrotIntro.get("welcome").render = (el) => { el.innerHTML = "<p>welcome</p>"; };
    ctx.CarrotIntroShell.open({ preview });
    Object.assign(ctx.CarrotIntro.ctx, { logsCoach: true, rebooting });
    ctx.CarrotIntroShell.finish();
    assert.deepEqual(calls, [expected], `rebooting=${rebooting} preview=${preview}`);
  }
});

test("pairing a new phone closes the find-me window it opened and keeps saying it worked", async () => {
  const ctx = loadIntro();
  let pending = null;
  ctx.setTimeout = (fn) => { pending = fn; return 1; };
  ctx.clearTimeout = () => {};
  const calls = [];
  let state = btState();
  ctx.CarrotIntroApi = {
    bluetooth: async () => state,
    bluetoothAction: async (op, data) => { calls.push([op, data]); return { ok: true }; },
  };
  const buttons = [];
  const slot = {
    innerHTML: "", querySelector: () => null,
    querySelectorAll: () => {
      buttons.length = 0;
      for (const [, act] of slot.innerHTML.matchAll(/data-bt-act="(\w+)"/g)) {
        const b = { dataset: { btAct: act }, addEventListener: (_t, fn) => { b.click = fn; } };
        buttons.push(b);
      }
      return buttons;
    },
  };
  const flush = () => new Promise((r) => setImmediate(r));
  const ready = [];
  const stop = ctx.CarrotIntroBt.pairing(slot, { ready: (on) => ready.push(on) });
  await flush();
  buttons.find((b) => b.dataset.btAct === "allow").click();
  await flush();
  state = btState({ devices: [PHONE], visible: 80 });
  pending();
  await flush();
  const done = ctx.CarrotIntro.t("btSuccess").replace("{name}", "Galaxy Fold7");
  assert.ok(slot.innerHTML.includes(done));
  state = btState({ devices: [PHONE] });
  pending();
  await flush();
  assert.ok(slot.innerHTML.includes(done), "still says it worked on the next read");
  assert.equal(ready.at(-1), true);
  stop();
  assert.deepEqual(JSON.parse(JSON.stringify(calls)), [["visible", { enabled: true }], ["visible", { enabled: false }]],
    "opened once, closed once on success, nothing more on leaving");
});

test("when copying is refused the install page shows the whole link to copy by hand", async () => {
  const ctx = loadIntro();
  let copyClick = null;
  const note = { innerHTML: "" };
  const copyBtn = { textContent: "", addEventListener: (_t, fn) => { copyClick = fn; } };
  const slot = { innerHTML: "", querySelector: (sel) => (sel === "[data-get-copy]" ? copyBtn : sel === "[data-get-note]" ? note : null) };
  // Carrot Web is plain http on the car's Wi-Fi: no clipboard API, and here the old copy command fails too.
  ctx.navigator = {};
  ctx.document = { createElement: () => ({ style: {}, setAttribute() {}, select() {}, remove() {} }),
    body: { appendChild() {} }, execCommand: () => false };
  ctx.setTimeout = () => 1;
  ctx.clearTimeout = () => {};
  ctx.CarrotIntroBt.install(slot);
  await copyClick();
  assert.equal(copyBtn.textContent, ctx.CarrotIntro.t("getCopy"));
  assert.ok(note.innerHTML.includes("https://apps.hyuklee.cc/#carrot-navi-bt"));
});

test("a device waiting on its first setup is asked only what driving needs", () => {
  const cases = [
    ["Hyundai", ["welcome", "car", "hda", "control", "lanechange", "legal", "outro"]],
    ["Chevrolet", ["welcome", "car", "long", "lanechange", "legal", "outro"]],
  ];
  for (const [maker, expected] of cases) {
    const ctx = loadIntro();
    const intro = ctx.CarrotIntro;
    intro.ctx.maker = maker;
    intro.ctx.device = "c4";
    intro.ctx.essential = true;
    // No Bluetooth navigation, external monitor, settings mode, screen guide or log how-to.
    assert.deepEqual(Array.from(intro.flow(), (s) => s.id), expected);
    assert.equal(intro.nextAfter("lanechange"), "legal");
    assert.equal(intro.nextAfter("legal"), "outro");
    intro.reset();
    assert.equal(intro.ctx.essential, false);
  }
});

test("only the server's setupRequired trims the flow, and never in a preview", () => {
  const shell = readFileSync(resolve(introDir, "shell.js"), "utf8");
  assert.match(shell, /ctx\.essential = !CarrotIntro\.ctx\.preview && globalThis\.__CARROT_BOOTSTRAP__\?\.intro\?\.setupRequired === true/);
});

test("the trimmed flow ends with where the rest lives, without the old name", () => {
  const ctx = loadIntro();
  for (const lang of ["ko", "en", "zh"]) {
    const note = ctx.CarrotIntroI18n[lang].outEssentialNote;
    assert.ok(note && note.length > 10, lang);
    assert.ok(!note.includes("당근") && !/carrot/i.test(note), lang);
  }
  assert.match(readFileSync(resolve(introDir, "steps/outro.js"), "utf8"), /if \(ctx\.essential\) notes\.push\(t\("outEssentialNote"\)\)/);
});

test("the update tour reads its own wording in every language, without the old name", () => {
  const intro = loadIntro();
  intro.CarrotIntro.ctx.lang = "ko";
  assert.match(intro.CarrotIntro.t("preview"), /미리보기/);
  intro.CarrotIntro.ctx.tour = true;
  assert.match(intro.CarrotIntro.t("preview"), /업데이트 안내/);
  assert.equal(intro.CarrotIntro.t("previewDone"), "시작하기");
  assert.equal(intro.CarrotIntro.t("previewClose"), "닫기");   // no Tour wording: the usual one
  for (const lang of ["ko", "en", "zh"]) {
    for (const key of ["previewTour", "btPreviewTour", "lnkPreviewTour", "previewDoneTour"]) {
      const text = intro.CarrotIntroI18n[lang][key];
      assert.ok(text, `${lang}.${key}`);
      assert.doesNotMatch(text, /당근|Carrot|carrot/, `${lang}.${key}`);
    }
  }
  intro.CarrotIntro.reset();
  assert.equal(intro.CarrotIntro.ctx.tour, false);
});

test("the update tour writes nothing but the mark that it was seen", async () => {
  const calls = [];
  const context = vm.createContext({
    navigator: { language: "ko-KR", languages: ["ko-KR"] }, console,
    fetch: async (url, init) => { calls.push([url, init?.method]); return { ok: true, json: async () => ({ ok: true }) }; },
  });
  context.globalThis = context;
  for (const file of ["i18n.js", "registry.js", "api.js"]) {
    vm.runInContext(readFileSync(resolve(introDir, file), "utf8"), context, { filename: file });
  }
  context.CarrotIntro.ctx.tour = true;
  context.CarrotIntro.ctx.preview = true;
  const api = context.CarrotIntroApi;
  for (const write of [() => api.setLong(true), () => api.setLaneChange(1), () => api.applyPreset("radar_long"),
    () => api.setHda(1), () => api.complete(), () => api.reboot(), () => api.setNaviSource(2)]) {
    assert.equal((await write()).preview, true);
  }
  assert.deepEqual(calls, []);
  await api.markTourSeen();
  assert.deepEqual(calls, [["/api/intro/tour_seen", "POST"]]);
});

test("the page gate opens the tour, and closing it marks it seen and enters the app", () => {
  const shell = readFileSync(resolve(introDir, "shell.js"), "utf8");
  assert.match(shell, /CarrotIntro\.ctx\.preview = preview === true \|\| CarrotIntro\.ctx\.tour;/);
  assert.match(shell, /if \(wasTour\) \{[\s\S]*?markTourSeen[\s\S]*?bootstrapWebStartPage\?\.\("intro"\)/);
  const nav = readFileSync(resolve(here, "../js/shared/ui/navigation.js"), "utf8");
  assert.match(nav, /CarrotIntroShell\.open\(\{ tour: window\.__CARROT_BOOTSTRAP__\?\.intro\?\.tour === true \}\)/);
});
