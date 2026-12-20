// Beginner mode (2026-12-21, user request): the settings page shows only what a new driver needs, and two of them
// are a single number instead of raw parameters.
//
//   Curve hug    step 0 = SteerRatioRate 80 %. Each +1 is +2 %: the vehicle model then thinks the wheel turns the car
//                less, asks for more torque and the car sits further inside the curve; each -1 sits further outside.
//                (selfdrive/controls/lib/steer_ratio.py: learned ratio x SteerRatioRate, used only while CustomSR <= 10)
//   Gap          step 0 = TFollowGap1..4 at their defaults 1.10 / 1.20 / 1.40 / 1.60 s. Each +1 adds 0.10 s to every
//                gap level (farther), each -1 takes 0.10 s away (closer). The levels keep their own spacing.
//
// Everything here is pure so the page script and the tests share it.

export const CURVE_PARAM = "SteerRatioRate";
export const CURVE_FIXED_PARAM = "CustomSR";
export const CURVE_BASE_RATE = 80;
export const CURVE_STEP_RATE = 2;
export const CURVE_MIN_STEP = -5;    // 70 %
export const CURVE_MAX_STEP = 10;    // 100 %: the learned ratio as it is
const CURVE_RATE_LIMITS = [30, 200]; // the parameter's own range (carrot_settings.json, steer_ratio.py)

export const GAP_PARAMS = Object.freeze(["TFollowGap1", "TFollowGap2", "TFollowGap3", "TFollowGap4"]);
export const GAP_BASE = Object.freeze([110, 120, 140, 160]);
export const GAP_STEP = 10;          // 0.10 s
export const GAP_MIN_STEP = -3;      // 0.80 / 0.90 / 1.10 / 1.30 s
export const GAP_MAX_STEP = 5;       // 1.60 / 1.70 / 1.90 / 2.10 s
const GAP_LIMITS = [40, 300];

// Sections and rows. "choice" values are listed in the order the buttons appear.
export const BEGINNER_SECTIONS = Object.freeze([
  Object.freeze({
    id: "steer",
    items: Object.freeze([
      Object.freeze({ kind: "curve", name: CURVE_PARAM }),
      Object.freeze({ kind: "choice", name: "LaneChangeNeedTorque", values: Object.freeze([0, 1, -1]) }),
      Object.freeze({ kind: "toggle", name: "AlwaysLateral" }),
    ]),
  }),
  Object.freeze({
    id: "speed",
    items: Object.freeze([
      Object.freeze({ kind: "gap", name: GAP_PARAMS[0] }),
      Object.freeze({ kind: "choice", name: "MyDrivingMode", values: Object.freeze([1, 2, 3, 4]) }),
      Object.freeze({ kind: "stepper", name: "AutoCurveSpeedFactor", step: 10, min: 50, max: 200, format: "percent" }),
      Object.freeze({ kind: "stepper", name: "StopDistanceCarrot", step: 50, min: 400, max: 1000, format: "meters" }),
      Object.freeze({ kind: "choice", name: "TrafficLightDetectMode", values: Object.freeze([0, 1, 2]) }),
      Object.freeze({ kind: "choice", name: "AutoNaviSpeedCtrlMode", values: Object.freeze([0, 1, 2, 3]) }),
    ]),
  }),
  Object.freeze({
    id: "sound",
    items: Object.freeze([
      Object.freeze({ kind: "stepper", name: "SoundVolumeAdjust", step: 10, min: 0, max: 200, format: "percent" }),
    ]),
  }),
]);

// Rows that only do something when openpilot drives the speed (the planner reads them). On a car under the stock
// cruise they are shown greyed out with the same reason as the gap-level setting (carrot_settings.json no_op_long).
export const OP_LONG_ONLY = Object.freeze([GAP_PARAMS[0], "MyDrivingMode", "StopDistanceCarrot", "TrafficLightDetectMode"]);

// Parameters the panel reads: every row plus what the two number controls and the distance hint depend on.
export function beginnerParamNames() {
  const names = new Set([CURVE_FIXED_PARAM, ...GAP_PARAMS, "CruiseGapLevels", "SpeedTFFactor", "StopDistanceCarrot"]);
  BEGINNER_SECTIONS.forEach((section) => section.items.forEach((item) => names.add(item.name)));
  return [...names];
}

export function beginnerItemCount() {
  return BEGINNER_SECTIONS.reduce((total, section) => total + section.items.length, 0);
}

function toNumber(value, fallback) {
  const number = Number(value);
  return Number.isFinite(number) ? number : fallback;
}

function clamp(value, low, high) {
  return Math.min(high, Math.max(low, value));
}

// ── Curve hug ──

// A fixed steer ratio (CustomSR above 10, i.e. above 1.0) replaces the learned one, and the rate is then unused.
export function curveFixedRatio(customSR) {
  const value = toNumber(customSR, 0);
  return value > 10 ? value / 10 : null;
}

export function curveStepFromRate(rate) {
  const value = toNumber(rate, CURVE_BASE_RATE);
  const exact = (value - CURVE_BASE_RATE) / CURVE_STEP_RATE;
  const step = Math.round(exact);
  return { step: Object.is(step, -0) ? 0 : step, exact: Math.abs(exact - step) < 1e-9 };
}

export function rateForCurveStep(step) {
  return clamp(CURVE_BASE_RATE + Math.round(toNumber(step, 0)) * CURVE_STEP_RATE, CURVE_RATE_LIMITS[0], CURVE_RATE_LIMITS[1]);
}

// The rate after pressing − (delta -1) or + (delta +1), or null when that button has nowhere to go. A value set in
// advanced mode outside the beginner range can still be brought back toward it.
export function nextCurveRate(rate, delta) {
  const { step } = curveStepFromRate(rate);
  const next = step + Math.sign(toNumber(delta, 0));
  if (next === step) return null;
  if (next > CURVE_MAX_STEP && next > step) return null;
  if (next < CURVE_MIN_STEP && next < step) return null;
  const nextRate = rateForCurveStep(next);
  return nextRate === toNumber(rate, NaN) ? null : nextRate;
}

// ── Gap ──

function gapValues(values) {
  return GAP_PARAMS.map((name, index) => toNumber(values?.[index] ?? values?.[name], GAP_BASE[index]));
}

// step: the nearest whole step of the average offset from the defaults. uniform: every level sits exactly on that
// step (false after the levels were tuned one by one in advanced mode).
export function gapStepFromValues(values) {
  const current = gapValues(values);
  const offsets = current.map((value, index) => value - GAP_BASE[index]);
  const mean = offsets.reduce((sum, offset) => sum + offset, 0) / offsets.length;
  const step = Math.round(mean / GAP_STEP);
  const uniform = offsets.every((offset) => offset === step * GAP_STEP);
  return { step: Object.is(step, -0) ? 0 : step, uniform };
}

// New TFollowGap1..4 values after − or +, or null when that button has nowhere to go. Every level moves by the same
// 0.10 s from where it is, so levels tuned one by one keep their spacing.
export function shiftGapValues(values, delta) {
  const direction = Math.sign(toNumber(delta, 0));
  if (!direction) return null;
  const current = gapValues(values);
  const { step } = gapStepFromValues(current);
  if (direction > 0 && step + 1 > GAP_MAX_STEP) return null;
  if (direction < 0 && step - 1 < GAP_MIN_STEP) return null;
  const next = current.map((value) => clamp(value + direction * GAP_STEP, GAP_LIMITS[0], GAP_LIMITS[1]));
  return next.every((value, index) => value === current[index]) ? null : next;
}

export function gapValuesForStep(step) {
  const value = Math.round(toNumber(step, 0));
  return GAP_BASE.map((base) => clamp(base + value * GAP_STEP, GAP_LIMITS[0], GAP_LIMITS[1]));
}

// carrot/t_follow.py get_speed_t_follow_factor: 10 is unchanged, the chosen factor is reached at 100 km/h.
export function speedTFollowFactor(setting, speedKph) {
  const atHundred = clamp(toNumber(setting, 10), 10, 30) * 0.1;
  return 1 + (atHundred - 1) * Math.max(0, toNumber(speedKph, 0)) / 100;
}

// The steady distance kept behind a car going the same speed (long_mpc desired_follow_distance with equal speeds):
// time gap x speed + the stop distance. Drive mode and the braking margin are left out (normal mode, steady speed).
export function followDistanceMeters(tfCentiseconds, speedKph, options = {}) {
  const tf = toNumber(tfCentiseconds, 0) / 100;
  const kph = Math.max(0, toNumber(speedKph, 0));
  const stopMeters = toNumber(options.stopDistanceCm, 600) / 100;
  return tf * speedTFollowFactor(options.speedTFFactor, kph) * (kph / 3.6) + stopMeters;
}

// ── Plain rows ──

export function nextStepperValue(item, value, delta) {
  const direction = Math.sign(toNumber(delta, 0));
  if (!direction || !item) return null;
  let current = toNumber(value, item.min);
  if (item.name === "SoundVolumeAdjust" && current < 0) current = 100;  // -1 (auto) plays as 100 %
  const snapped = Math.round(current / item.step) * item.step;
  const base = direction > 0 ? (snapped > current ? snapped - item.step : snapped) : (snapped < current ? snapped + item.step : snapped);
  const next = clamp(base + direction * item.step, item.min, item.max);
  return next === current ? null : next;
}
