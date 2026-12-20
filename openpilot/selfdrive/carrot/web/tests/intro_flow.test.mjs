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
const STEP_FILES = ["welcome", "restore", "car", "hda", "control", "long", "lanechange", "mode", "legal", "logs", "outro"];

function loadIntro() {
  const context = vm.createContext({ navigator: { language: "ko-KR", languages: ["ko-KR"] }, console });
  context.globalThis = context;
  const run = (file) => vm.runInContext(readFileSync(resolve(introDir, file), "utf8"), context, { filename: file });
  run("i18n.js");
  run("registry.js");
  for (const step of STEP_FILES) run(`steps/${step}.js`);
  return context;
}

function translations(lang) {
  let pack = null;
  const context = vm.createContext({ window: { CarrotTranslations: { register: (_code, value) => { pack = value; } } } });
  vm.runInContext(readFileSync(resolve(here, `../js/translations/${lang}.js`), "utf8"), context);
  return pack.strings;
}

function flowFor(maker) {
  const ctx = loadIntro();
  ctx.CarrotIntro.ctx.maker = maker;
  // Array.from: the vm's arrays have another realm's prototype and deepEqual tells them apart.
  return { ids: Array.from(ctx.CarrotIntro.flow(), (s) => s.id), intro: ctx.CarrotIntro };
}

test("the entry file loads every step file the test knows", () => {
  const index = readFileSync(resolve(introDir, "index.js"), "utf8");
  for (const step of STEP_FILES) assert.match(index, new RegExp(`steps/${step}\\.js`));
});

test("Hyundai, Kia and Genesis go through the HDA and harness preset steps", () => {
  for (const maker of ["Hyundai", "Kia", "Genesis"]) {
    const { ids, intro } = flowFor(maker);
    assert.deepEqual(ids, ["welcome", "car", "hda", "control", "lanechange", "mode", "legal", "logs", "outro"]);
    assert.equal(intro.nextAfter("car"), "hda");
    assert.equal(intro.nextAfter("hda"), "control");
    assert.equal(intro.nextAfter("control"), "lanechange");
  }
});

test("other cars skip both Hyundai-only steps and are asked about long control instead", () => {
  for (const maker of ["Chevrolet", "Cadillac", "Toyota", ""]) {
    const { ids, intro } = flowFor(maker);
    assert.deepEqual(ids, ["welcome", "car", "long", "lanechange", "mode", "legal", "logs", "outro"]);
    assert.equal(intro.nextAfter("car"), "long");
    assert.equal(intro.nextAfter("long"), "lanechange");
    assert.equal(intro.nextAfter("mode"), "legal");
    assert.equal(intro.nextAfter("legal"), "logs");
    assert.equal(intro.nextAfter("logs"), "outro");
    assert.equal(intro.nextAfter("outro"), null);
  }
});

test("every language has the same intro keys", () => {
  const { CarrotIntroI18n } = loadIntro();
  const keys = (lang) => Object.keys(CarrotIntroI18n[lang]).sort();
  assert.deepEqual(keys("en"), keys("ko"));
  assert.deepEqual(keys("zh"), keys("ko"));
  for (const lang of ["ko", "en", "zh"]) {
    assert.equal(CarrotIntroI18n[lang].logsSteps.length, 4, lang);
    assert.ok(CarrotIntroI18n[lang].carAuto, lang);
  }
});

test("the log how-to names the menus exactly as the Logs page shows them", () => {
  const { CarrotIntroI18n } = loadIntro();
  for (const lang of ["ko", "en", "zh"]) {
    const ui = translations(lang);
    const text = CarrotIntroI18n[lang].logsSteps.join(" ");
    assert.ok(text.includes(`${ui.logs} › ${ui.logs_dashcam}`), `${lang}: Logs › Dashcam`);
    assert.ok(text.includes(ui.upload_recent_logs.replace("{count}", "5")), `${lang}: recent 5`);
    assert.ok(text.includes(ui.upload_selected), `${lang}: upload selected`);
    const reasonTitle = ui.upload_reason_title.replace(/\s*[(（][^)）]*[)）]\s*$/, "");
    assert.ok(text.includes(reasonTitle), `${lang}: reason box "${reasonTitle}"`);
  }
});

async function finishOutro({ maker, preset = null, restored = false, long = null, laneChange = null, settingsMode = null }) {
  const ctx = loadIntro();
  const calls = [];
  let onClick = null;
  const cta = { disabled: false, addEventListener: (_type, fn) => { onClick = fn; } };
  ctx.CarrotIntroApi = {
    applyPreset: async (name) => { calls.push(["applyPreset", name]); return { ok: true }; },
    setLong: async (on) => { calls.push(["setLong", on]); return { ok: true }; },
    setLaneChange: async (value) => { calls.push(["setLaneChange", value]); return { ok: true }; },
    setSettingsMode: async (mode) => { calls.push(["setSettingsMode", mode]); return { ok: true }; },
    complete: async (reason) => { calls.push(["complete", reason]); return { ok: true }; },
  };
  ctx.CarrotIntroShell = { finish: () => calls.push(["finish"]), error: (msg) => calls.push(["error", msg]) };
  Object.assign(ctx.CarrotIntro.ctx, { maker, preset, restored, long, laneChange, settingsMode });
  ctx.CarrotIntro.get("outro").render({ innerHTML: "", querySelector: () => cta });
  await onClick();
  return JSON.parse(JSON.stringify(calls));
}

test("finishing applies the chosen preset only on a Hyundai/Kia/Genesis car", async () => {
  assert.deepEqual(await finishOutro({ maker: "Hyundai", preset: "camera_long" }),
    [["applyPreset", "camera_long"], ["complete", "user_finished"], ["finish"]]);
  // A preset left over from going back and picking a GM car must not be written to it.
  assert.deepEqual(await finishOutro({ maker: "Chevrolet", preset: "stock" }),
    [["complete", "user_finished"], ["finish"]]);
  assert.deepEqual(await finishOutro({ maker: "Hyundai", preset: "stock", restored: true }),
    [["complete", "restored_file"], ["finish"]]);
});

test("finishing writes the basic setup answers, and nothing for a step that was skipped", async () => {
  assert.deepEqual(await finishOutro({ maker: "Chevrolet", long: true, laneChange: 1, settingsMode: "expert" }),
    [["setLong", true], ["setLaneChange", 1], ["setSettingsMode", "expert"], ["complete", "user_finished"], ["finish"]]);
  // Skipped (null) answers are not written: the device keeps what it has.
  assert.deepEqual(await finishOutro({ maker: "Chevrolet" }), [["complete", "user_finished"], ["finish"]]);
  // "Off" is an answer, not a skip.
  assert.deepEqual(await finishOutro({ maker: "Toyota", long: false, laneChange: -1 }),
    [["setLong", false], ["setLaneChange", -1], ["complete", "user_finished"], ["finish"]]);
  // Long control left over from going back and picking a Hyundai car is not written: its preset decides long.
  assert.deepEqual(await finishOutro({ maker: "Hyundai", preset: "stock", long: true, laneChange: 0 }),
    [["applyPreset", "stock"], ["setLaneChange", 0], ["complete", "user_finished"], ["finish"]]);
  // A restored backup already holds the car settings; only the web view choice can still apply.
  assert.deepEqual(await finishOutro({ maker: "Chevrolet", restored: true, long: true, laneChange: 1, settingsMode: "beginner" }),
    [["setSettingsMode", "beginner"], ["complete", "restored_file"], ["finish"]]);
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
  assert.deepEqual(Array.from(skippable), ["car", "long", "lanechange", "mode"]);
  for (const id of ["welcome", "legal", "logs", "outro"]) assert.ok(!ctx.CarrotIntro.get(id).skippable, id);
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
