/**
 * Settings that change nothing right now, declared in carrot_settings.json.
 *
 * A parameter can carry `"inactive_when": [{ "when": <condition>, "ko": ..., "en": ..., "zh": ... }]`.
 * When a condition holds for the car the comma last started with and the
 * values now saved, the row is shown greyed out with the reason and its value
 * cannot be changed (user request 2026-12-18: settings that make no difference
 * for this car, or that another setting such as NNFF turns into dead values).
 *
 * One choice of a select can be out of reach the same way, by its value:
 * `"option_inactive_when": { "4": [{ "when": ..., "ko": ..., "en": ..., "zh": ... }] }`.
 *
 * Conditions are evaluated with three values: true, false and unknown. A row
 * is disabled only when its condition is definitely true, so a missing value,
 * a car that has not been fingerprinted yet (no CarParams) or a fact the server
 * could not read always leaves the setting usable.
 *
 * Condition forms:
 *   { "param": "NNFF", "eq": 0 }            saved value of another setting
 *   { "vehicle": "car", "in": [...] }       fact about the car (catalog.vehicle)
 *   { "ref": "nnff_steering" }              named condition (catalog.setting_conditions)
 *   { "always": true }                      the value is never read by anything (a dead setting)
 *   { "all": [...] } / { "any": [...] } / { "not": {...} }
 * Comparisons: eq, ne, in, not_in, lt, le, gt, ge, prefix, not_prefix.
 */

const UNKNOWN = Symbol("unknown");
const COMPARISONS = Object.freeze(["eq", "ne", "in", "not_in", "lt", "le", "gt", "ge", "prefix", "not_prefix"]);
const MAX_REF_DEPTH = 8;

function isPlainObject(value) {
  return Boolean(value) && typeof value === "object" && !Array.isArray(value);
}

// Saved values arrive as booleans (BOOL params), numbers or numeric text.
// Anything else (a damaged value, an object) is unknown rather than guessed.
export function normalizeSettingRuleValue(value) {
  if (value === undefined || value === null) return UNKNOWN;
  if (typeof value === "boolean") return value ? 1 : 0;
  if (typeof value === "number") return Number.isFinite(value) ? value : UNKNOWN;
  if (typeof value === "string") {
    const text = value.trim();
    if (!text) return UNKNOWN;
    const number = Number(text);
    return Number.isFinite(number) ? number : text;
  }
  return UNKNOWN;
}

function sameValue(left, right) {
  const a = normalizeSettingRuleValue(left);
  const b = normalizeSettingRuleValue(right);
  if (a === UNKNOWN || b === UNKNOWN) return false;
  return a === b;
}

function compare(actual, condition) {
  const op = COMPARISONS.find((name) => name in condition);
  if (!op) return UNKNOWN;
  const expected = condition[op];
  if (op === "prefix" || op === "not_prefix") {
    if (typeof actual !== "string" || typeof expected !== "string") return UNKNOWN;
    const starts = actual.startsWith(expected);
    return op === "prefix" ? starts : !starts;
  }
  if (op === "in" || op === "not_in") {
    if (!Array.isArray(expected)) return UNKNOWN;
    const found = expected.some((candidate) => sameValue(actual, candidate));
    return op === "in" ? found : !found;
  }
  if (op === "eq") return sameValue(actual, expected);
  if (op === "ne") return !sameValue(actual, expected);
  const a = normalizeSettingRuleValue(actual);
  const b = normalizeSettingRuleValue(expected);
  if (typeof a !== "number" || typeof b !== "number") return UNKNOWN;
  if (op === "lt") return a < b;
  if (op === "le") return a <= b;
  if (op === "gt") return a > b;
  return a >= b;
}

function evaluate(condition, context, depth) {
  if (!isPlainObject(condition) || depth > MAX_REF_DEPTH) return UNKNOWN;
  if (condition.always === true) return true;
  if (Array.isArray(condition.all)) {
    let unknown = false;
    for (const child of condition.all) {
      const result = evaluate(child, context, depth);
      if (result === false) return false;
      if (result === UNKNOWN) unknown = true;
    }
    return unknown ? UNKNOWN : true;
  }
  if (Array.isArray(condition.any)) {
    let unknown = false;
    for (const child of condition.any) {
      const result = evaluate(child, context, depth);
      if (result === true) return true;
      if (result === UNKNOWN) unknown = true;
    }
    return unknown ? UNKNOWN : false;
  }
  if ("not" in condition) {
    const result = evaluate(condition.not, context, depth);
    return result === UNKNOWN ? UNKNOWN : !result;
  }
  if (typeof condition.ref === "string") {
    const named = context.conditions?.[condition.ref];
    return named === undefined ? UNKNOWN : evaluate(named, context, depth + 1);
  }
  if (typeof condition.param === "string") {
    const value = context.getValue(condition.param);
    if (normalizeSettingRuleValue(value) === UNKNOWN) return UNKNOWN;
    return compare(value, condition);
  }
  if (typeof condition.vehicle === "string") {
    const vehicle = context.vehicle;
    if (!isPlainObject(vehicle) || !(condition.vehicle in vehicle)) return UNKNOWN;
    const value = vehicle[condition.vehicle];
    if (value === null || value === undefined) return UNKNOWN;
    return compare(typeof value === "boolean" ? (value ? 1 : 0) : value, condition);
  }
  return UNKNOWN;
}

export function evaluateSettingCondition(condition, context = {}) {
  const result = evaluate(condition, {
    vehicle: context.vehicle || null,
    conditions: context.conditions || {},
    getValue: typeof context.getValue === "function" ? context.getValue : () => undefined,
  }, 0);
  return result === UNKNOWN ? null : result;
}

function localizedReason(rule, language) {
  if (language === "zh") return rule.zh || rule.en || rule.ko || "";
  if (language === "ko") return rule.ko || rule.en || rule.zh || "";
  return rule.en || rule.ko || rule.zh || "";
}

/**
 * @returns null when the setting matters (or might), otherwise the first rule
 * that holds: { reason, rule }.
 */
export function evaluateSettingInactive(item, context = {}) {
  const rules = Array.isArray(item?.inactive_when) ? item.inactive_when : [];
  for (const rule of rules) {
    if (!isPlainObject(rule)) continue;
    if (evaluateSettingCondition(rule.when, context) === true) {
      return Object.freeze({ reason: localizedReason(rule, context.language || "en"), rule });
    }
  }
  return null;
}

/** The same for one choice of a select. */
export function evaluateSettingOptionInactive(item, value, context = {}) {
  return evaluateSettingInactive({ inactive_when: item?.option_inactive_when?.[String(value)] }, context);
}

function collectParams(condition, conditions, names, seen, depth) {
  if (!isPlainObject(condition) || depth > MAX_REF_DEPTH) return;
  if (typeof condition.param === "string") names.add(condition.param);
  ["all", "any"].forEach((key) => {
    if (Array.isArray(condition[key])) {
      condition[key].forEach((child) => collectParams(child, conditions, names, seen, depth));
    }
  });
  if ("not" in condition) collectParams(condition.not, conditions, names, seen, depth);
  if (typeof condition.ref === "string" && !seen.has(condition.ref)) {
    seen.add(condition.ref);
    collectParams(conditions?.[condition.ref], conditions, names, seen, depth + 1);
  }
}

/** Names of the other settings whose saved values decide whether this one matters. */
export function settingInactiveDependencies(item, conditions = {}) {
  const names = new Set();
  const seen = new Set();
  [item?.inactive_when, ...Object.values(item?.option_inactive_when || {})].forEach((rules) => {
    (Array.isArray(rules) ? rules : []).forEach((rule) => collectParams(rule?.when, conditions, names, seen, 0));
  });
  return [...names];
}
