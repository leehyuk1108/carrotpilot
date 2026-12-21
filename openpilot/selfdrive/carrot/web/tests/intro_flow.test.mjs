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
  for (const file of ["pager", "mocks"]) assert.match(index, new RegExp(`\\./${file}\\.js`));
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
    assert.equal(pack.naviPages.length, 4, lang);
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

test("the Bluetooth pictures name the buttons the Bluetooth tool shows", () => {
  const source = readFileSync(resolve(here, "../src/features/tools/bluetooth.js"), "utf8");
  const { CarrotIntroI18n } = loadIntro();
  // The tool is Korean or English; Chinese gets the English one.
  for (const [lang, toolLang] of [["ko", "ko"], ["en", "en"], ["zh", "en"]]) {
    const mk = CarrotIntroI18n[lang];
    for (const word of [mk.mkAddPhone, mk.mkAllowFind, mk.mkConfirm]) {
      assert.ok(source.includes(`"${word}"`), `${lang}: "${word}" is a ${toolLang} label in bluetooth.js`);
    }
  }
});

test("every guide page has a picture, and every page a step draws exists", () => {
  const ctx = loadIntro();
  for (const lang of ["ko", "en", "zh"]) {
    ctx.CarrotIntro.ctx.lang = lang;
    const pack = ctx.CarrotIntroI18n[lang];
    assert.equal(ctx.CarrotIntroMocks.count.logs, pack.logsPages.length);
    assert.equal(ctx.CarrotIntroMocks.count.navi, pack.naviPages.length);
    for (let i = 0; i < pack.logsPages.length; i += 1) assert.match(ctx.CarrotIntroMocks.logs(i), /class="im/);
    for (let i = 0; i < pack.naviPages.length; i += 1) assert.match(ctx.CarrotIntroMocks.navi(i), /class="im/);
  }
});

async function finishOutro({ maker, preset = null, restored = false, long = null, laneChange = null, settingsMode = null,
  monitor = null, navi = null, reboot = false, rebootFails = false }) {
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
  Object.assign(ctx.CarrotIntro.ctx, { maker, preset, restored, long, laneChange, settingsMode, monitor, navi });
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
    outRebootFailed: ctx.CarrotIntro.t("outRebootFailed") };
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
    hidden: false, innerHTML: "", textContent: "",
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
  const skip = made.find((el) => el.className === "intro-ghost intro-skip");
  assert.ok(skip, "skip button");
  assert.equal(skip.textContent, ctx.CarrotIntroI18n.ko.skipSetup);
  const before = made.length;
  skip.listeners.click();
  await new Promise((r) => setImmediate(r));
  const panes = made.slice(before).filter((el) => el.className === "intro-pane");
  assert.equal(panes.at(-1)?.dataset.introStep, "legal");
  assert.equal(made.slice(before).some((el) => el.className === "intro-ghost intro-skip"), false, "no skip on legal");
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
