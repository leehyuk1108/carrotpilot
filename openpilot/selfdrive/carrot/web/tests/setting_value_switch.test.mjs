import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import { planRulerGlide, releaseSpeed, rulerDragAt, rulerGlideAt } from "../src/features/settings/ruler_glide.js";
import {
  isSettingSwitchedOff,
  pickSettingSwitchValue,
  settingSwitchRange,
  settingValueSwitch,
} from "../src/features/settings/value_switch.js";

const catalog = JSON.parse(readFileSync(new URL("../../../carrot_settings.json", import.meta.url), "utf8"));
const item = (name) => catalog.params.find((entry) => entry.name === name);

test("a catalog entry says which value means automatic or off, and the switch follows the saved value", () => {
  assert.equal(settingValueSwitch(item("SteerActuatorDelay")).kind, "auto");
  assert.equal(settingValueSwitch(item("StopBrakeEase")).kind, "off");
  assert.equal(settingValueSwitch(item("SteerRatioRate")), null);
  assert.equal(settingValueSwitch(null), null);
  assert.equal(isSettingSwitchedOff(item("SteerActuatorDelay"), "0"), true);
  assert.equal(isSettingSwitchedOff(item("SteerActuatorDelay"), 30), false);
  assert.equal(isSettingSwitchedOff(item("SoundVolumeAdjust"), -1), true);
  assert.equal(isSettingSwitchedOff(item("SoundVolumeAdjust"), 0), false);  // 0 mutes, it is not automatic
  assert.equal(isSettingSwitchedOff(item("SteerActuatorDelay"), ""), false);
});

test("turning the switch on takes the last number in use, then the start value, then the default, and never the special one", () => {
  const delay = item("SteerActuatorDelay");
  assert.equal(pickSettingSwitchValue(delay), 30);
  assert.equal(pickSettingSwitchValue(delay, { remembered: 42, changes: [{ prev: 12, next: 0 }] }), 42);
  assert.equal(pickSettingSwitchValue(delay, { changes: [{ prev: 12, next: 0 }, { prev: 30, next: 12 }] }), 12);
  assert.equal(pickSettingSwitchValue(delay, { remembered: 0, changes: [{ prev: "x", next: 9999 }] }), 30);
  assert.equal(pickSettingSwitchValue(item("SoundVolumeAdjust")), 100);     // the default there is 0 (muted)
  assert.equal(pickSettingSwitchValue(item("AutoRoadSpeedLimitOffset")), 0);
  // Steering limits differ per car: with nothing to go by the sheet asks instead of guessing.
  for (const name of ["CustomSteerMax", "CustomSteerDeltaUp", "CustomSteerDeltaDown", "CustomSR", "CameraYawTrimDeg"]) {
    assert.equal(pickSettingSwitchValue(item(name)), null, name);
  }
});

test("while on, stepping down stops above the special value and keeps the step's grid", () => {
  const delay = item("SteerActuatorDelay");
  assert.deepEqual(settingSwitchRange(delay, { current: 30, step: 1 }), { min: 1, max: 300 });
  assert.deepEqual(settingSwitchRange(delay, { current: 30, step: 10 }), { min: 10, max: 300 });
  assert.deepEqual(settingSwitchRange(delay, { current: 3, step: 10 }), { min: 3, max: 300 });
  assert.equal(settingSwitchRange(item("SoundVolumeAdjust"), { current: 100, step: 5 }).min, 0);
  // Off now (the detail screen has no switch): the whole range stays reachable.
  assert.equal(settingSwitchRange(delay, { current: 0, step: 1 }).min, 0);
  // A special value in the middle of the range does not split it.
  assert.equal(settingSwitchRange(item("ApplyModelSpeed"), { current: 100, step: 10 }).min, -120);
  assert.equal(settingSwitchRange(item("SteerRatioRate"), { current: 80, step: 1 }).min, Number(item("SteerRatioRate").min));
});

test("every declared special value is a usable number setting", () => {
  const declared = catalog.params.filter((entry) => entry.auto_value !== undefined || entry.off_value !== undefined);
  assert.ok(declared.length >= 39);
  for (const entry of declared) {
    const spec = settingValueSwitch(entry);
    assert.ok(spec.value >= entry.min && spec.value <= entry.max, entry.name);
    assert.ok(!(entry.auto_value !== undefined && entry.off_value !== undefined), entry.name);
    assert.ok(!entry.options, `${entry.name}: named choices have their own list`);
    if (spec.kind === "auto") for (const lang of ["ko", "en", "zh"]) assert.ok(entry.auto_note?.[lang], `${entry.name} ${lang}`);
    if (entry.start_value !== undefined) {
      assert.ok(entry.start_value >= entry.min && entry.start_value <= entry.max && entry.start_value !== spec.value, entry.name);
    }
  }
});

const PX = 11;
const roll = (options) => {
  const plan = planRulerGlide({ from: 30, start: 30, step: 1, pxPerStep: PX, min: 1, max: 300, ...options });
  const frames = [];
  for (let t = 0; ; t += 16) {
    const frame = rulerGlideAt(plan, t);
    frames.push(frame);
    if (frame.done) return { plan, frames, last: frames[frames.length - 1] };
  }
};

test("a fast release keeps the finger's speed at first and slows to a stop on a step", () => {
  const { plan, frames, last } = roll({ speedPx: -1.5 });
  assert.equal(plan.rolls, true);
  assert.ok(last.value > 50 && Number.isInteger(last.value));
  assert.equal(last.position, last.value);
  const firstPx = (frames[1].position - frames[0].position) * PX / 16;
  assert.ok(Math.abs(firstPx - 1.5) < 0.12, `starts at the finger's speed: ${firstPx}`);
  const steps = frames.slice(1).map((frame, index) => frame.position - frames[index].position);
  assert.ok(steps.every((step, index) => step >= -1e-9 && (index === 0 || step <= steps[index - 1] + 1e-6)), "only slows down");
});

test("the roll goes the finger's way, further when faster, and stops at the ends of the range", () => {
  assert.ok(roll({ speedPx: 1.5, from: 200, start: 200 }).last.value < 200);
  assert.ok(roll({ speedPx: -3 }).last.value > roll({ speedPx: -1 }).last.value);
  const end = roll({ speedPx: 4, from: 20, start: 20 });
  assert.equal(end.last.value, 1);
  assert.ok(end.frames.length * 16 < end.plan.duration, "stops when it reaches the end");
});

test("a slow or reduced-motion release only settles on the nearest step", () => {
  assert.equal(roll({ speedPx: -0.1, from: 34.4 }).last.value, 34);
  assert.equal(roll({ speedPx: -0.1, from: 34.6 }).last.value, 35);
  const still = planRulerGlide({ from: 34.4, start: 30, step: 1, speedPx: -3, pxPerStep: PX, min: 1, max: 300, reducedMotion: true });
  assert.deepEqual(rulerGlideAt(still, 0), { position: 34, value: 34, done: true });
  assert.deepEqual(rulerDragAt({ from: 0.2, start: 30, step: 1, min: 1, max: 300 }), { position: 1, value: 1 });
});

test("a finger that rested before letting go does not throw the ruler", () => {
  const samples = [0, 12, 24, 36, 48].map((t) => ({ t, x: 100 + t * 1.2 }));
  assert.ok(Math.abs(releaseSpeed(samples, 50) - 1.2) < 1e-9);
  assert.equal(releaseSpeed(samples, 200), 0);
  assert.equal(releaseSpeed([{ t: 0, x: 0 }], 1), 0);
  assert.equal(releaseSpeed([{ t: 0, x: 0 }, { t: 5, x: 500 }], 6), 4);
  // Only the last moves count: a fast start that ends slowly is a slow release.
  assert.ok(releaseSpeed([{ t: 0, x: 0 }, { t: 50, x: 300 }, { t: 200, x: 302 }, { t: 260, x: 305 }], 262) < 0.1);
});
