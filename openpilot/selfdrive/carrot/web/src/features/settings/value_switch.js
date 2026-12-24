/**
 * Numbers with one special value that means "automatic" or "off".
 *
 * carrot_settings.json marks that value with `"auto_value"` (the car's own, learned or live value is used) or
 * `"off_value"` (the function is off). The value sheet then puts a switch (Auto / Manual, or Off / On) above the
 * number, and the number is only live while the switch is on (user request 2026-12-24: "0 is live, 1 and up is the
 * value ... put a toggle at the top"). The saved value stays what it always was: 0 or -1 for automatic / off.
 *
 * Optional companions:
 *   "start_value": the number used the first time the switch is turned on, where the default is the special value
 *   "auto_note": { ko, en, zh }  what automatic does, one short sentence
 * Without a usable start the sheet asks for the number instead of guessing one (steering limits differ per car).
 */

function finite(value) {
  if (value === null || value === undefined || value === "") return NaN;
  return Number(value);
}

export function settingValueSwitch(item) {
  const kind = item?.auto_value !== undefined ? "auto" : (item?.off_value !== undefined ? "off" : "");
  if (!kind) return null;
  const value = finite(kind === "auto" ? item.auto_value : item.off_value);
  if (!Number.isFinite(value)) return null;
  return { kind, value, note: kind === "auto" ? item.auto_note || null : null };
}

export function isSettingSwitchedOff(item, value) {
  const spec = settingValueSwitch(item);
  const number = finite(value);
  return Boolean(spec) && Number.isFinite(number) && number === spec.value;
}

/**
 * The number the switch turns on with: the last one in use (this page first, then the change history, newest first),
 * else "start_value", else the default. null when none of them is a usable number.
 */
export function pickSettingSwitchValue(item, options = {}) {
  const spec = settingValueSwitch(item);
  if (!spec) return null;
  const min = finite(item.min);
  const max = finite(item.max);
  const usable = (raw) => {
    const number = finite(raw);
    if (!Number.isFinite(number) || number === spec.value) return null;
    if ((Number.isFinite(min) && number < min) || (Number.isFinite(max) && number > max)) return null;
    return number;
  };
  const candidates = [options.remembered];
  (Array.isArray(options.changes) ? options.changes : []).forEach((change) => candidates.push(change?.next, change?.prev));
  candidates.push(item.start_value, item.default);
  for (const candidate of candidates) {
    const number = usable(candidate);
    if (number !== null) return number;
  }
  return null;
}

/**
 * The range the number moves in while the switch is on. When the special value is the lowest one, stepping down by
 * `step` stops one step above it: off / automatic is the switch's job, not something − slides into by accident.
 */
export function settingSwitchRange(item, options = {}) {
  const min = finite(item?.min);
  const max = finite(item?.max);
  const spec = settingValueSwitch(item);
  const current = finite(options.current);
  const step = Math.abs(finite(options.step));
  if (!spec || spec.value !== min || !Number.isFinite(current) || !(step > 0) || current <= spec.value) return { min, max };
  const stepsDown = Math.ceil((current - spec.value) / step - 1e-9) - 1;
  return { min: Number((current - Math.max(0, stepsDown) * step).toFixed(6)), max };
}
