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
const STEP_FILES = ["welcome", "restore", "car", "hda", "control", "legal", "logs", "outro"];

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
    assert.deepEqual(ids, ["welcome", "car", "hda", "control", "legal", "logs", "outro"]);
    assert.equal(intro.nextAfter("car"), "hda");
  }
});

test("other cars skip both Hyundai-only steps and go from the car to the legal notice", () => {
  for (const maker of ["Chevrolet", "Cadillac", "Toyota", ""]) {
    const { ids, intro } = flowFor(maker);
    assert.deepEqual(ids, ["welcome", "car", "legal", "logs", "outro"]);
    assert.equal(intro.nextAfter("car"), "legal");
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

async function finishOutro({ maker, preset, restored = false }) {
  const ctx = loadIntro();
  const calls = [];
  let onClick = null;
  const cta = { disabled: false, addEventListener: (_type, fn) => { onClick = fn; } };
  ctx.CarrotIntroApi = {
    applyPreset: async (name) => { calls.push(["applyPreset", name]); return { ok: true }; },
    complete: async (reason) => { calls.push(["complete", reason]); return { ok: true }; },
  };
  ctx.CarrotIntroShell = { finish: () => calls.push(["finish"]), error: (msg) => calls.push(["error", msg]) };
  Object.assign(ctx.CarrotIntro.ctx, { maker, preset, restored });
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
