// Beginner mode (2026-12-21): the two number controls (curve hug, following distance), the plain steppers, and that
// every row is a real catalog setting with buttons inside its range.
import assert from "node:assert/strict";
import test from "node:test";
import { readFileSync } from "node:fs";
import { dirname, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import vm from "node:vm";

import * as beginner from "../src/features/settings/beginner.js";

const here = dirname(fileURLToPath(import.meta.url));
const catalog = JSON.parse(readFileSync(resolve(here, "../../../carrot_settings.json"), "utf8"));
const byName = Object.fromEntries(catalog.params.map((p) => [p.name, p]));
const items = beginner.BEGINNER_SECTIONS.flatMap((section) => section.items);

function translations(lang) {
  let pack = null;
  const context = vm.createContext({ window: { CarrotTranslations: { register: (_code, value) => { pack = value; } } } });
  vm.runInContext(readFileSync(resolve(here, `../js/translations/${lang}.js`), "utf8"), context);
  return pack.strings;
}

test("curve hug 0 is the 80 % default and each step is 2 %", () => {
  assert.equal(byName.SteerRatioRate.default, 80);
  assert.equal(beginner.rateForCurveStep(0), 80);
  assert.equal(beginner.rateForCurveStep(1), 82);
  assert.equal(beginner.rateForCurveStep(-1), 78);
  assert.deepEqual(beginner.curveStepFromRate(80), { step: 0, exact: true });
  assert.deepEqual(beginner.curveStepFromRate(100), { step: 10, exact: true });
  assert.deepEqual(beginner.curveStepFromRate(83), { step: 2, exact: false });  // 1.5 rounds up
  assert.deepEqual(beginner.curveStepFromRate(undefined), { step: 0, exact: true });
});

test("curve hug + raises the live ratio (further inside) and - lowers it, within 70..100 %", () => {
  assert.equal(beginner.nextCurveRate(80, 1), 82);
  assert.equal(beginner.nextCurveRate(80, -1), 78);
  assert.equal(beginner.nextCurveRate(100, 1), null);
  assert.equal(beginner.nextCurveRate(70, -1), null);
  // An off-grid value from expert mode moves to the next whole step.
  assert.equal(beginner.nextCurveRate(83, -1), 82);
  // A value outside the beginner range can still be brought back toward it, never further away.
  assert.equal(beginner.nextCurveRate(130, -1), 128);
  assert.equal(beginner.nextCurveRate(130, 1), null);
  assert.equal(beginner.nextCurveRate(50, 1), 52);
  assert.equal(beginner.nextCurveRate(50, -1), null);
  const { min, max } = byName.SteerRatioRate;
  for (let step = beginner.CURVE_MIN_STEP; step <= beginner.CURVE_MAX_STEP; step += 1) {
    const rate = beginner.rateForCurveStep(step);
    assert.ok(rate >= min && rate <= max, `${rate}`);
  }
});

test("a fixed steer ratio above 1.0 overrides the live ratio", () => {
  assert.equal(beginner.curveFixedRatio(0), null);
  assert.equal(beginner.curveFixedRatio(10), null);
  assert.equal(beginner.curveFixedRatio(162), 16.2);
  assert.equal(beginner.curveFixedRatio("165"), 16.5);
  // Same rule as the catalog's greyed-out condition on SteerRatioRate.
  assert.deepEqual(byName.SteerRatioRate.inactive_when[0].when, { param: "CustomSR", gt: 10 });
});

test("following distance moves every gap level by 0.1 s and keeps their spacing", () => {
  assert.deepEqual(beginner.GAP_BASE, [110, 120, 140, 160]);
  beginner.GAP_PARAMS.forEach((name, i) => assert.equal(byName[name].default, beginner.GAP_BASE[i], name));
  assert.deepEqual(beginner.gapStepFromValues([110, 120, 140, 160]), { step: 0, uniform: true });
  assert.deepEqual(beginner.shiftGapValues([110, 120, 140, 160], 1), [120, 130, 150, 170]);
  assert.deepEqual(beginner.shiftGapValues([110, 120, 140, 160], -1), [100, 110, 130, 150]);
  assert.deepEqual(beginner.gapStepFromValues([120, 130, 150, 170]), { step: 1, uniform: true });
  // Levels tuned one by one: the number is the rounded average, and a press keeps the spacing.
  assert.deepEqual(beginner.gapStepFromValues({ TFollowGap1: 100, TFollowGap2: 125, TFollowGap3: 140, TFollowGap4: 180 }),
    { step: 0, uniform: false });
  assert.deepEqual(beginner.shiftGapValues([100, 125, 140, 180], 1), [110, 135, 150, 190]);
  // Ends of the range.
  assert.equal(beginner.shiftGapValues(beginner.gapValuesForStep(beginner.GAP_MAX_STEP), 1), null);
  assert.equal(beginner.shiftGapValues(beginner.gapValuesForStep(beginner.GAP_MIN_STEP), -1), null);
  assert.deepEqual(beginner.gapValuesForStep(beginner.GAP_MIN_STEP), [80, 90, 110, 130]);
  for (const value of [...beginner.gapValuesForStep(beginner.GAP_MIN_STEP), ...beginner.gapValuesForStep(beginner.GAP_MAX_STEP)]) {
    assert.ok(value >= byName.TFollowGap1.min && value <= byName.TFollowGap1.max);
  }
});

test("the distance hint is time gap x speed + stop distance, with the speed factor", () => {
  // 1.2 s at 100 km/h = 33.3 m, plus 6 m stop distance.
  assert.ok(Math.abs(beginner.followDistanceMeters(120, 100, { stopDistanceCm: 600 }) - (1.2 * 100 / 3.6 + 6)) < 1e-9);
  // SpeedTFFactor 15 = x1.5 at 100 km/h, x1.25 at 50 km/h.
  assert.ok(Math.abs(beginner.speedTFollowFactor(15, 100) - 1.5) < 1e-9);
  assert.ok(Math.abs(beginner.speedTFollowFactor(15, 50) - 1.25) < 1e-9);
  assert.equal(beginner.speedTFollowFactor(undefined, 100), 1);
  assert.equal(beginner.followDistanceMeters(120, 0, { stopDistanceCm: 550 }), 5.5);
});

test("steppers snap to their grid, stop at the ends, and treat automatic volume as 100 %", () => {
  const curve = items.find((item) => item.name === "AutoCurveSpeedFactor");
  assert.equal(beginner.nextStepperValue(curve, 100, 1), 110);
  assert.equal(beginner.nextStepperValue(curve, 105, 1), 110);
  assert.equal(beginner.nextStepperValue(curve, 105, -1), 100);
  assert.equal(beginner.nextStepperValue(curve, 200, 1), null);
  assert.equal(beginner.nextStepperValue(curve, 50, -1), null);
  const volume = items.find((item) => item.name === "SoundVolumeAdjust");
  assert.equal(beginner.nextStepperValue(volume, -1, 1), 110);
  assert.equal(beginner.nextStepperValue(volume, -1, -1), 90);
  assert.equal(beginner.nextStepperValue(volume, 0, -1), null);
  const stop = items.find((item) => item.name === "StopDistanceCarrot");
  assert.equal(beginner.nextStepperValue(stop, 550, 1), 600);
  assert.equal(beginner.nextStepperValue(stop, 550, -1), 500);
});

test("every row is a catalog setting and its buttons stay inside the catalog range", () => {
  for (const item of items) {
    const p = byName[item.name];
    assert.ok(p, item.name);
    if (item.kind === "choice") {
      for (const value of item.values) assert.ok(value >= p.min && value <= p.max, `${item.name} ${value}`);
    }
    if (item.kind === "stepper") {
      assert.ok(item.min >= p.min && item.max <= p.max, item.name);
    }
    if (item.kind === "toggle") assert.deepEqual([p.min, p.max], [0, 1], item.name);
  }
  for (const name of beginner.beginnerParamNames()) assert.ok(byName[name], name);
  assert.equal(beginner.beginnerItemCount(), items.length);
  for (const name of beginner.OP_LONG_ONLY) assert.ok(items.some((item) => item.name === name), name);
});

test("every beginner label exists in all three languages", () => {
  const packs = Object.fromEntries(["ko", "en", "zh"].map((lang) => [lang, translations(lang)]));
  const keys = ["setting_mode_label", "setting_mode_beginner", "setting_mode_expert"];
  for (const section of beginner.BEGINNER_SECTIONS) keys.push(`setting_beginner_section_${section.id}`);
  for (const item of items) {
    if (item.kind === "choice" || item.kind === "toggle" || item.kind === "stepper") keys.push(`setting_beginner_${item.name}_title`);
    if (item.kind === "choice") {
      for (const value of item.values) keys.push(`setting_beginner_${item.name}_${value}`, `setting_beginner_${item.name}_${value}_desc`);
    }
    if (item.kind === "toggle" || item.kind === "stepper") keys.push(`setting_beginner_${item.name}_hint`);
  }
  const all = (lang) => Object.keys(packs[lang]).filter((key) => key.startsWith("setting_beginner_") || key.startsWith("setting_mode_")).sort();
  assert.deepEqual(all("en"), all("ko"));
  assert.deepEqual(all("zh"), all("ko"));
  // Every fixed label the page script asks for, too (the per-item ones are built from names above).
  const page = readFileSync(resolve(here, "../js/pages/setting_beginner.js"), "utf8");
  for (const match of page.matchAll(/text\("((?:setting_beginner|setting_mode)_[a-z_]+)"/g)) keys.push(match[1]);
  assert.ok(keys.includes("setting_beginner_curve_rate"));
  for (const lang of ["ko", "en", "zh"]) {
    for (const key of keys) assert.ok(packs[lang][key], `${lang}: ${key}`);
  }
});
