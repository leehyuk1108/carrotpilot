import assert from "node:assert/strict";
import test from "node:test";
import { readFileSync } from "node:fs";
import { dirname, resolve } from "node:path";
import { fileURLToPath } from "node:url";

import {
  evaluateSettingCondition,
  evaluateSettingInactive,
  evaluateSettingOptionInactive,
  normalizeSettingRuleValue,
  settingInactiveDependencies,
} from "../src/features/settings/inactive.js";

const here = dirname(fileURLToPath(import.meta.url));
const catalogFile = resolve(here, "../../../carrot_settings.json");

function context(values = {}, vehicle = null, conditions = {}) {
  return { vehicle, conditions, language: "ko", getValue: (name) => values[name] };
}

test("saved values compare as numbers whether they arrive as booleans, numbers or text", () => {
  assert.equal(normalizeSettingRuleValue(true), 1);
  assert.equal(normalizeSettingRuleValue(false), 0);
  assert.equal(normalizeSettingRuleValue("2"), 2);
  assert.equal(evaluateSettingCondition({ param: "NNFF", eq: 0 }, context({ NNFF: false })), true);
  assert.equal(evaluateSettingCondition({ param: "NNFF", eq: 1 }, context({ NNFF: "1" })), true);
  assert.equal(evaluateSettingCondition({ param: "X", in: [1, 2] }, context({ X: 2 })), true);
  assert.equal(evaluateSettingCondition({ param: "X", not_in: [1, 2] }, context({ X: 3 })), true);
  assert.equal(evaluateSettingCondition({ param: "X", lt: 4 }, context({ X: 3 })), true);
  assert.equal(evaluateSettingCondition({ param: "X", ge: 4 }, context({ X: 3 })), false);
});

test("a missing value, an unread car or an unknown comparison never disables a setting", () => {
  assert.equal(evaluateSettingCondition({ param: "NNFF", eq: 0 }, context({})), null);
  assert.equal(evaluateSettingCondition({ param: "NNFF", eq: 0 }, context({ NNFF: { damaged: true } })), null);
  assert.equal(evaluateSettingCondition({ vehicle: "car", ne: "CHEVROLET_TRAVERSE" }, context({}, null)), null);
  assert.equal(evaluateSettingCondition({ vehicle: "car", ne: "CHEVROLET_TRAVERSE" }, context({}, {})), null);
  assert.equal(evaluateSettingCondition({ param: "NNFF", between: [0, 1] }, context({ NNFF: 0 })), null);
  assert.equal(evaluateSettingCondition({ ref: "missing" }, context({})), null);
  const item = { inactive_when: [{ when: { vehicle: "car", ne: "CHEVROLET_TRAVERSE" }, ko: "트래버스 전용" }] };
  assert.equal(evaluateSettingInactive(item, context({}, null)), null);
});

test("all/any/not keep unknown apart from false", () => {
  const known = { param: "A", eq: 1 };
  const unknown = { param: "B", eq: 1 };
  assert.equal(evaluateSettingCondition({ all: [known, unknown] }, context({ A: 1 })), null);
  assert.equal(evaluateSettingCondition({ all: [known, unknown] }, context({ A: 0 })), false);
  assert.equal(evaluateSettingCondition({ any: [known, unknown] }, context({ A: 1 })), true);
  assert.equal(evaluateSettingCondition({ any: [known, unknown] }, context({ A: 0 })), null);
  assert.equal(evaluateSettingCondition({ not: unknown }, context({})), null);
  assert.equal(evaluateSettingCondition({ not: known }, context({ A: 0 })), true);
});

test("an always rule disables the setting even before the car is known", () => {
  assert.equal(evaluateSettingCondition({ always: true }, context({}, null)), true);
  assert.equal(evaluateSettingCondition({ always: false }, context({}, null)), null);
});

test("vehicle facts compare as text, booleans and prefixes", () => {
  const vehicle = { car: "CHEVROLET_TRAVERSE", brand: "gm", nnff_model: true, steer_control: "torque" };
  assert.equal(evaluateSettingCondition({ vehicle: "car", prefix: "CHEVROLET_" }, context({}, vehicle)), true);
  assert.equal(evaluateSettingCondition({ vehicle: "car", not_prefix: "CHEVROLET_" }, context({}, vehicle)), false);
  assert.equal(evaluateSettingCondition({ vehicle: "nnff_model", eq: true }, context({}, vehicle)), true);
  assert.equal(evaluateSettingCondition({ vehicle: "brand", in: ["hyundai"] }, context({}, vehicle)), false);
});

test("the first rule that holds gives the reason in the page language, and refs reach their params", () => {
  const conditions = { custom_off: { param: "LateralTorqueCustom", eq: 0 } };
  const item = {
    inactive_when: [
      { when: { vehicle: "steer_control", eq: "angle" }, ko: "각도 조향", en: "Angle steering" },
      { when: { ref: "custom_off" }, ko: "직접 입력 꺼짐", en: "Custom off", zh: "自定义关闭" },
    ],
  };
  const result = evaluateSettingInactive(item, context({ LateralTorqueCustom: 0 }, { steer_control: "torque" }, conditions));
  assert.equal(result.reason, "직접 입력 꺼짐");
  assert.equal(evaluateSettingInactive(item, { ...context({ LateralTorqueCustom: 0 }, {}, conditions), language: "zh" }).reason, "自定义关闭");
  assert.equal(evaluateSettingInactive(item, context({ LateralTorqueCustom: 1 }, { steer_control: "torque" }, conditions)), null);
  assert.deepEqual(settingInactiveDependencies(item, conditions), ["LateralTorqueCustom"]);
});

// The catalogue itself: every rule must be one the evaluator can decide, name settings that exist and explain
// itself in all three languages, so a typo cannot silently leave a setting enabled (or disable the wrong one).
const catalog = JSON.parse(readFileSync(catalogFile, "utf8"));
const names = new Set(catalog.params.map((item) => item.name));
const conditions = catalog.setting_conditions || {};
const VEHICLE_FACTS = new Set([
  "brand", "car", "steer_control", "lateral", "op_long", "pcm_cruise", "radar_unavailable", "flags", "nnff_model",
  "comma_nn_first",
]);
const OPS = ["eq", "ne", "in", "not_in", "lt", "le", "gt", "ge", "prefix", "not_prefix"];
// Device toggles outside the catalogue a rule may read (params_bulk reads any param).
const DEVICE_PARAMS = new Set(["ExperimentalMode"]);

function checkCondition(condition, where) {
  assert.ok(condition && typeof condition === "object" && !Array.isArray(condition), `${where}: condition object`);
  if (Array.isArray(condition.all) || Array.isArray(condition.any)) {
    const children = condition.all || condition.any;
    assert.ok(children.length > 0, `${where}: empty all/any`);
    children.forEach((child, index) => checkCondition(child, `${where}[${index}]`));
    return;
  }
  if ("not" in condition) return checkCondition(condition.not, `${where}.not`);
  if ("always" in condition) {
    assert.equal(condition.always, true, `${where}: always must be true`);
    assert.equal(Object.keys(condition).length, 1, `${where}: always stands alone`);
    return;
  }
  if ("ref" in condition) {
    assert.ok(condition.ref in conditions, `${where}: unknown ref ${condition.ref}`);
    return;
  }
  const ops = OPS.filter((op) => op in condition);
  assert.equal(ops.length, 1, `${where}: exactly one comparison`);
  if ("param" in condition) {
    assert.ok(names.has(condition.param) || DEVICE_PARAMS.has(condition.param), `${where}: unknown setting ${condition.param}`);
  }
  else assert.ok(VEHICLE_FACTS.has(condition.vehicle), `${where}: unknown vehicle fact ${condition.vehicle}`);
}

test("every named condition and inactive_when rule in carrot_settings.json is well formed", () => {
  Object.entries(conditions).forEach(([name, condition]) => checkCondition(condition, `setting_conditions.${name}`));
  let rules = 0;
  catalog.params.forEach((item) => {
    (item.inactive_when || []).forEach((rule, index) => {
      rules += 1;
      checkCondition(rule.when, `${item.name}.inactive_when[${index}]`);
      ["ko", "en", "zh"].forEach((language) => {
        assert.ok(String(rule[language] || "").trim(), `${item.name}.inactive_when[${index}] needs a ${language} reason`);
      });
      assert.ok(!settingInactiveDependencies({ inactive_when: [rule] }, conditions).includes(item.name),
        `${item.name} cannot depend on itself`);
    });
  });
  assert.ok(rules > 0);
});

test("the low-speed steering limit cannot be lifted on GM cars, which keep their minimum", () => {
  const item = catalog.params.find((entry) => entry.name === "DisableMinSteerSpeed");
  const inactive = (vehicle) => evaluateSettingInactive(item, context({ DisableMinSteerSpeed: 1 }, vehicle, conditions));
  assert.match(inactive({ car: "CHEVROLET_BOLT_EUV", brand: "gm" }).reason, /최소 조향 속도/);
  assert.equal(inactive({ car: "HYUNDAI_SONATA", brand: "hyundai" }), null);
  assert.equal(inactive({}), null);
});

test("NNFF is listed in its menu, not only found by search", () => {
  const nnff = catalog.params.find((item) => item.name === "NNFF");
  assert.notEqual(nnff.search_only, true);
});

// E2E longitudinal control (ExperimentalAutospeed, the openpilot 1.0 planner) leaves the ACC-only settings unused, but
// only while Experimental mode is on: in normal cruise they still apply, so they must stay usable then.
test("E2E longitudinal control greys out the ACC-only settings only while Experimental mode is on", () => {
  const e2eOnly = ["CruiseMaxVals0", "CruiseMaxVals1", "CruiseMaxVals2", "CruiseMaxVals3", "CruiseMaxVals4",
    "CruiseMaxVals5", "CruiseMaxVals6", "CruiseCoastingPercent", "LeadAccelResponse", "LeadAccelResponseTF1",
    "LeadAccelResponseTF2", "LeadAccelResponseTF3", "LeadAccelResponseTF4", "Lead2Predecel", "CutInEarlyBrake",
    // 2026-12-21: the model drives, so Carrot's spacing, traffic stops, map/curve/bump/road caps and set speed changes go too
    "CruiseEcoControl", "StopDistanceCarrot", "AChangeCostStarting", "TrafficStopDistanceAdjust", "TFollowGap1",
    "TFollowGap2", "TFollowGap3", "TFollowGap4", "SpeedTFFactor", "DynamicTFollowLC", "TFollowDecelBoost", "MyDrivingMode",
    "MyDrivingModeAuto", "AutoCurveSpeedFactor", "AutoCurveSpeedLowerLimit", "TurnSpeedControlMode", "MapTurnSpeedFactor",
    "AutoNaviSpeedBumpTime", "AutoNaviSpeedBumpSpeed", "AutoNaviSpeedBumpEndDistance", "AutoRoadSpeedAdjust",
    "AutoSpeedUptoRoadSpeedLimit", "ApplyModelSpeed", "TrafficLightDetectMode",
    // Codex review 2026-12-21: turn slowing, the signal assist and Hyundai's carrot cruise turn braking
    "AutoTurnControlSpeedTurn", "AutoTurnControlTurnEnd", "SignalAssistMode"];
  const hyundaiOnly = ["CarrotCruiseAtcDecel"];   // greyed out on a GM already, for that reason first
  const marked = catalog.params.filter((item) => (item.inactive_when || []).some((rule) => rule.when?.ref === "e2e_long_1p0"))
    .map((item) => item.name);
  assert.deepEqual(marked.sort(), [...e2eOnly, ...hyundaiOnly].sort());
  const vehicle = { car: "CHEVROLET_TRAVERSE", brand: "gm", op_long: true, radar_unavailable: false };
  const state = (values) => context(values, vehicle, conditions);
  e2eOnly.forEach((name) => {
    const item = catalog.params.find((entry) => entry.name === name);
    const on = evaluateSettingInactive(item, state({ ExperimentalAutospeed: 1, ExperimentalMode: true }));
    assert.ok(on && on.reason.includes("E2E"), `${name} should be greyed out`);
    assert.equal(evaluateSettingInactive(item, state({ ExperimentalAutospeed: 1, ExperimentalMode: false })), null, name);
    assert.equal(evaluateSettingInactive(item, state({ ExperimentalAutospeed: 0, ExperimentalMode: true })), null, name);
    // a value the page could not read never disables a setting
    assert.equal(evaluateSettingInactive(item, state({ ExperimentalAutospeed: 1 })), null, name);
    assert.deepEqual(settingInactiveDependencies(item, conditions).filter((dep) => dep.startsWith("Experimental")).sort(),
      ["ExperimentalAutospeed", "ExperimentalMode"]);
  });
  const toggle = catalog.params.find((item) => item.name === "ExperimentalAutospeed");
  assert.equal(toggle.title, "E2E 가감속 제어(0)");
  assert.ok(!/실험 모드:/.test(toggle.title) && !/Experimental mode:/.test(toggle.etitle));
});

test("the display mode over the camera picture can be chosen only with the Jetson as the display host", () => {
  const item = catalog.params.find((entry) => entry.name === "ClusterHudDisplayMode");
  const blocked = (value, values) => evaluateSettingOptionInactive(item, value, context(values, {}, conditions));
  assert.equal(blocked(4, { ClusterHudOutput: 0 }).reason, "젯슨 출력 전용");
  assert.equal(blocked("4", { ClusterHudOutput: "0" }).reason, "젯슨 출력 전용");
  assert.equal(blocked(4, { ClusterHudOutput: 1 }), null);
  assert.equal(blocked(4, {}), null);   // not read yet
  assert.equal(blocked(3, { ClusterHudOutput: 0 }), null);
  assert.equal(evaluateSettingInactive(item, context({ ClusterHudOutput: 0 }, {}, conditions)), null);
  assert.ok(settingInactiveDependencies(item, conditions).includes("ClusterHudOutput"));
});

test("every option_inactive_when rule is well formed and names a choice there is", () => {
  const items = catalog.params.filter((item) => item.option_inactive_when);
  assert.ok(items.length > 0);
  items.forEach((item) => {
    Object.entries(item.option_inactive_when).forEach(([value, rules]) => {
      assert.ok(Number(value) >= item.min && Number(value) <= item.max && item.options, `${item.name}: choice ${value}`);
      assert.ok(Array.isArray(rules) && rules.length > 0);
      rules.forEach((rule, index) => {
        checkCondition(rule.when, `${item.name}.option_inactive_when.${value}[${index}]`);
        ["ko", "en", "zh"].forEach((language) => assert.ok(String(rule[language] || "").trim(), `${item.name} needs a ${language} reason`));
      });
    });
  });
});
