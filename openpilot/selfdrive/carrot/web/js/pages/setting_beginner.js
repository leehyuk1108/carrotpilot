"use strict";

// Beginner mode on the settings page (user request 2026-12-21).
//
// The CarrotPilot tab shows a switch between beginner and expert. Beginner (the default, a device-wide web setting
// "settings_mode") hides the group list and the search and shows one page of the settings a new driver needs:
// curve hug and gap as a single number each, plus a few plain rows. Expert is the page as it always was.
// The rows write the same Params as the expert page (setParam), so both views always agree.
// Row definitions and the number mapping live in src/features/settings/beginner.js (CarrotSettingsRuntime.beginner).

(function () {
  const model = window.CarrotSettingsRuntime?.beginner;
  if (!model) throw new Error("CarrotSettingsRuntime.beginner is unavailable");

  const MODE_KEY = "settings_mode";
  const WATCHED = new Set(model.beginnerParamNames());

  let values = null;          // last values read from the device, by parameter name
  let loadPromise = null;
  let loadError = "";
  const busy = new Set();     // rows with a write in flight

  const text = (key, fallback, vars) => getUIText(key, fallback, vars);

  function settingsMode() {
    const value = typeof getWebSettingByKey === "function" ? getWebSettingByKey(MODE_KEY, "beginner") : "beginner";
    return value === "expert" ? "expert" : "beginner";
  }

  function isBeginner() {
    return settingsMode() === "beginner";
  }

  function pageEl() {
    return document.getElementById("pageSetting");
  }

  function num(value, fallback = 0) {
    const n = Number(value);
    return Number.isFinite(n) ? n : fallback;
  }

  function signed(step) {
    if (step > 0) return `+${step}`;
    if (step < 0) return `\u2212${Math.abs(step)}`;
    return "0";
  }

  // ── values ──

  async function loadValues(force = false) {
    if (values && !force) return values;
    if (loadPromise) return loadPromise;
    loadPromise = bulkGet(model.beginnerParamNames())
      .then((next) => {
        values = { ...next };
        loadError = "";
        // Shared with the expert page so its rows and the greyed-out rules see the same values.
        settingValueRepository.applyValues?.(next);
        return values;
      })
      .catch((error) => {
        loadError = error?.message || String(error);
        throw error;
      })
      .finally(() => { loadPromise = null; });
    return loadPromise;
  }

  // setParam announces the stored value (the server may clamp it) with carrot:paramchange, which updates `values`.
  async function write(name, value) {
    await setParam(name, value, { source: "web_ui" });
    if (typeof cacheSettingValue === "function") cacheSettingValue(name, values?.[name] ?? value);
    if (typeof scheduleSettingGroupDecor === "function") scheduleSettingGroupDecor();
  }

  async function runWrite(rowKey, task) {
    if (busy.has(rowKey)) return;
    busy.add(rowKey);
    render();
    try {
      await task();
    } catch (error) {
      showAppToast(error?.message || String(error), { tone: "error" });
      await loadValues(true).catch(() => {});
    } finally {
      busy.delete(rowKey);
      render({ focus: document.activeElement?.dataset?.sbFocus || "" });
    }
  }

  // ── catalog facts ──

  function catalogItem(name) {
    return typeof findSettingItemByName === "function" ? findSettingItemByName(name)?.item || null : null;
  }

  function inactiveReason(name) {
    const item = catalogItem(name);
    let state = typeof getSettingInactiveState === "function" ? getSettingInactiveState(item) : null;
    if (!state && model.OP_LONG_ONLY.includes(name)) {
      // Same rule and wording as the gap-level setting: openpilot does not drive this car's speed.
      state = typeof getSettingInactiveState === "function" ? getSettingInactiveState(catalogItem("CruiseGapLevels")) : null;
    }
    if (!state) return "";
    return state.reason || text("setting_inactive_reason_default", "This setting has no effect right now.");
  }

  // ── rendering ──

  function rowShell(item, inner, { reason = "", extraClass = "" } = {}) {
    const classes = ["sb-row", `sb-row--${item.kind}`, extraClass];
    if (reason) classes.push("is-inactive");
    if (busy.has(item.name)) classes.push("is-busy");
    return `<div class="${classes.filter(Boolean).join(" ")}" data-sb-row="${escapeHtml(item.name)}">${inner}${
      reason ? `<p class="sb-row__reason">${escapeHtml(reason)}</p>` : ""}</div>`;
  }

  // − [middle] +
  function stepButtons(name, canDown, canUp, disabled, labels, middle) {
    const dis = (ok) => (disabled || !ok ? " disabled" : "");
    return `<button type="button" class="sb-step" data-sb-act="down" data-sb-name="${name}" data-sb-focus="${name}:down"`
      + ` aria-label="${escapeHtml(labels.down)}"${dis(canDown)}>\u2212</button>`
      + middle
      + `<button type="button" class="sb-step" data-sb-act="up" data-sb-name="${name}" data-sb-focus="${name}:up"`
      + ` aria-label="${escapeHtml(labels.up)}"${dis(canUp)}>+</button>`;
  }

  function scaleHtml(step, min, max, leftLabel, rightLabel) {
    const span = max - min;
    const at = Math.min(max, Math.max(min, step));
    const pos = ((at - min) / span) * 100;
    const zero = ((0 - min) / span) * 100;
    return `<div class="sb-scale" aria-hidden="true">
        <span class="sb-scale__end">${escapeHtml(leftLabel)}</span>
        <span class="sb-scale__track"><i class="sb-scale__zero" style="left:${zero}%"></i><i class="sb-scale__dot" style="left:${pos}%"></i></span>
        <span class="sb-scale__end">${escapeHtml(rightLabel)}</span>
      </div>`;
  }

  function renderCurve(item) {
    const rate = num(values[model.CURVE_PARAM], model.CURVE_BASE_RATE);
    const fixed = model.curveFixedRatio(values[model.CURVE_FIXED_PARAM]);
    const { step } = model.curveStepFromRate(rate);
    const disabled = busy.has(item.name);
    const canDown = model.nextCurveRate(rate, -1) !== null;
    const canUp = model.nextCurveRate(rate, 1) !== null;
    const fixedNote = fixed === null ? "" : `<div class="sb-row__note">
        <span>${escapeHtml(text("setting_beginner_curve_fixed", "A fixed steer ratio {ratio} is in use, so this does nothing now.", { ratio: fixed.toFixed(1) }))}</span>
        <button type="button" class="sb-link" data-sb-act="curve-auto" data-sb-name="${item.name}" data-sb-focus="${item.name}:auto"${disabled ? " disabled" : ""}>${
          escapeHtml(text("setting_beginner_curve_use_auto", "Use the learned ratio"))}</button>
      </div>`;
    const inner = `
      <div class="sb-row__head">
        <span class="sb-row__title">${escapeHtml(text("setting_beginner_curve_title", "Curve hug"))}</span>
      </div>
      <p class="sb-row__hint">${escapeHtml(text("setting_beginner_curve_hint", "+ holds the car further inside a curve, \u2212 further outside."))}</p>
      <div class="sb-dial">
        ${stepButtons(item.name, canDown, canUp, disabled, {
          down: text("setting_beginner_curve_down", "Further outside"),
          up: text("setting_beginner_curve_up", "Further inside"),
        }, `<div class="sb-dial__mid" aria-live="polite">
          <output class="sb-dial__value${step ? " is-changed" : ""}">${signed(step)}</output>
          <span class="sb-dial__rate${step ? " is-changed" : ""}">${escapeHtml(text("setting_beginner_curve_rate", "SR rate {rate}%", { rate: Math.round(rate) }))}</span>
        </div>`)}
      </div>
      ${scaleHtml(step, model.CURVE_MIN_STEP, model.CURVE_MAX_STEP,
        text("setting_beginner_curve_outside", "Outside"), text("setting_beginner_curve_inside", "Inside"))}
      <p class="sb-row__meta">${escapeHtml(text("setting_beginner_curve_meta", "0 is the default ({base}%) · each step is {step}%", { base: model.CURVE_BASE_RATE, step: model.CURVE_STEP_RATE }))}</p>
      ${fixedNote}`;
    return rowShell(item, inner, { extraClass: fixed === null ? "" : "is-overridden" });
  }

  function renderGap(item) {
    const reason = inactiveReason(item.name);
    const gaps = model.GAP_PARAMS.map((name, index) => num(values[name], model.GAP_BASE[index]));
    const { step, uniform } = model.gapStepFromValues(gaps);
    const disabled = busy.has(item.name) || Boolean(reason);
    const canDown = model.shiftGapValues(gaps, -1) !== null;
    const canUp = model.shiftGapValues(gaps, 1) !== null;
    const levels = Math.min(4, Math.max(2, Math.round(num(values.CruiseGapLevels, 4))));
    const options = { speedTFFactor: values.SpeedTFFactor, stopDistanceCm: values.StopDistanceCarrot };
    const cells = gaps.slice(0, levels).map((cs, index) => {
      const meters = Math.round(model.followDistanceMeters(cs, 100, options));
      return `<div class="sb-gap__cell">
          <span class="sb-gap__level">${escapeHtml(text("setting_beginner_gap_level", "Step {n}", { n: index + 1 }))}</span>
          <b class="sb-gap__sec">${escapeHtml(text("setting_beginner_gap_seconds", "{s} s", { s: (cs / 100).toFixed(2) }))}</b>
          <span class="sb-gap__m">${escapeHtml(text("setting_beginner_gap_meters", "about {m} m", { m: meters }))}</span>
        </div>`;
    }).join("");
    const inner = `
      <div class="sb-row__head">
        <span class="sb-row__title">${escapeHtml(text("setting_beginner_gap_title", "Following distance"))}</span>
      </div>
      <p class="sb-row__hint">${escapeHtml(text("setting_beginner_gap_hint", "+ follows farther back, \u2212 closer."))}</p>
      <div class="sb-dial">
        ${stepButtons(item.name, canDown, canUp, disabled, {
          down: text("setting_beginner_gap_down", "Closer"),
          up: text("setting_beginner_gap_up", "Farther"),
        }, `<output class="sb-dial__value${step ? " is-changed" : ""}" aria-live="polite">${signed(step)}</output>`)}
      </div>
      ${scaleHtml(step, model.GAP_MIN_STEP, model.GAP_MAX_STEP,
        text("setting_beginner_gap_closer", "Closer"), text("setting_beginner_gap_farther", "Farther"))}
      <div class="sb-gap">${cells}</div>
      <p class="sb-row__meta">${escapeHtml(text("setting_beginner_gap_meta", "For each gap button step · behind a car at 100 km/h"))}</p>
      ${uniform ? "" : `<p class="sb-row__meta">${escapeHtml(text("setting_beginner_gap_custom", "These steps were set one by one. Each press moves every step by 0.1 s."))}</p>`}`;
    return rowShell(item, inner, { reason });
  }

  function renderChoice(item) {
    const reason = inactiveReason(item.name);
    const current = num(values[item.name], item.values[0]);
    const disabled = busy.has(item.name) || Boolean(reason);
    const buttons = item.values.map((value) => {
      const picked = value === current;
      return `<button type="button" class="sb-seg__item${picked ? " is-picked" : ""}" role="radio" aria-checked="${picked}"`
        + ` data-sb-act="pick" data-sb-name="${item.name}" data-sb-value="${value}" data-sb-focus="${item.name}:${value}"${disabled ? " disabled" : ""}>`
        + `${escapeHtml(text(`setting_beginner_${item.name}_${value}`, String(value)))}</button>`;
    }).join("");
    const known = item.values.includes(current);
    const desc = known
      ? text(`setting_beginner_${item.name}_${current}_desc`, "")
      : text("setting_beginner_other_value", "Set to {value} in expert mode.", { value: current });
    const inner = `
      <div class="sb-row__head">
        <span class="sb-row__title">${escapeHtml(text(`setting_beginner_${item.name}_title`, item.name))}</span>
      </div>
      <div class="sb-seg" role="radiogroup" aria-label="${escapeHtml(text(`setting_beginner_${item.name}_title`, item.name))}">${buttons}</div>
      ${desc ? `<p class="sb-row__hint">${escapeHtml(desc)}</p>` : ""}`;
    return rowShell(item, inner, { reason });
  }

  function renderToggle(item) {
    const reason = inactiveReason(item.name);
    const on = num(values[item.name], 0) > 0;
    const disabled = busy.has(item.name) || Boolean(reason);
    const title = text(`setting_beginner_${item.name}_title`, item.name);
    const inner = `
      <div class="sb-row__head">
        <span class="sb-row__title">${escapeHtml(title)}</span>
        <button type="button" class="sb-switch${on ? " is-on" : ""}" role="switch" aria-checked="${on}" aria-label="${escapeHtml(title)}"
          data-sb-act="toggle" data-sb-name="${item.name}" data-sb-focus="${item.name}:toggle"${disabled ? " disabled" : ""}><i></i></button>
      </div>
      <p class="sb-row__hint">${escapeHtml(text(`setting_beginner_${item.name}_hint`, ""))}</p>`;
    return rowShell(item, inner, { reason });
  }

  function formatStepper(item, value) {
    if (item.name === "SoundVolumeAdjust") {
      if (value === 0) return text("setting_beginner_off", "Off");
      if (value < 0) return text("setting_beginner_percent", "{v}%", { v: 100 });
    }
    if (item.format === "meters") return text("setting_beginner_meters", "{v} m", { v: (value / 100).toFixed(1) });
    return text("setting_beginner_percent", "{v}%", { v: value });
  }

  function renderStepper(item) {
    const reason = inactiveReason(item.name);
    const value = num(values[item.name], item.min);
    const disabled = busy.has(item.name) || Boolean(reason);
    const canDown = model.nextStepperValue(item, value, -1) !== null;
    const canUp = model.nextStepperValue(item, value, 1) !== null;
    const title = text(`setting_beginner_${item.name}_title`, item.name);
    const inner = `
      <div class="sb-row__head">
        <span class="sb-row__title">${escapeHtml(title)}</span>
        <span class="sb-inline">
          ${stepButtons(item.name, canDown, canUp, disabled, {
            down: text("setting_beginner_less", "Less"),
            up: text("setting_beginner_more", "More"),
          }, `<output class="sb-inline__value" aria-live="polite">${escapeHtml(formatStepper(item, value))}</output>`)}
        </span>
      </div>
      <p class="sb-row__hint">${escapeHtml(text(`setting_beginner_${item.name}_hint`, ""))}</p>`;
    return rowShell(item, inner, { reason });
  }

  const RENDERERS = { curve: renderCurve, gap: renderGap, choice: renderChoice, toggle: renderToggle, stepper: renderStepper };

  function visibleSections() {
    return model.BEGINNER_SECTIONS.map((section) => ({
      ...section,
      // A setting the catalog does not show for this car (hidden_brands) stays out of beginner mode too.
      items: section.items.filter((item) => !SETTINGS || catalogItem(item.name)),
    })).filter((section) => section.items.length);
  }

  function visibleCount() {
    return visibleSections().reduce((sum, section) => sum + section.items.length, 0);
  }

  function renderPanel(box) {
    if (!values) {
      box.innerHTML = loadError
        ? `<div class="sb-state"><p>${escapeHtml(text("setting_beginner_load_failed", "Could not read the settings: {error}", { error: loadError }))}</p>
            <button type="button" class="sb-link" data-sb-act="retry">${escapeHtml(text("setting_beginner_retry", "Try again"))}</button></div>`
        : `<div class="sb-state sb-state--loading">${escapeHtml(text("setting_beginner_loading", "Reading settings…"))}</div>`;
      return;
    }
    box.innerHTML = `<p class="sb-intro">${escapeHtml(text("setting_beginner_intro", "Only the settings you need. Everything else is in expert mode."))}</p>`
      + visibleSections().map((section) => `
        <section class="sb-section">
          <h3 class="sb-section__title">${escapeHtml(text(`setting_beginner_section_${section.id}`, section.id))}</h3>
          <div class="sb-card">${section.items.map((item) => RENDERERS[item.kind](item)).join("")}</div>
        </section>`).join("");
  }

  function renderModeSwitch(host) {
    const mode = settingsMode();
    const opt = (value, key, fallback) => `<button type="button" class="sb-mode__item${mode === value ? " is-picked" : ""}" role="radio"`
      + ` aria-checked="${mode === value}" data-sb-mode="${value}">${escapeHtml(text(key, fallback))}</button>`;
    host.innerHTML = `<div class="sb-mode" role="radiogroup" aria-label="${escapeHtml(text("setting_mode_label", "Settings view"))}">`
      + opt("beginner", "setting_mode_beginner", "Beginner")
      + opt("expert", "setting_mode_expert", "Expert · all settings")
      + `</div>`;
  }

  function syncHomeSubtitle() {
    const sub = document.getElementById("settingHomeSub");
    if (!sub || !isBeginner() || !values) return;
    const car = typeof currentCarLastKnownLabel === "string" ? currentCarLastKnownLabel.trim() : "";
    const count = visibleCount();
    sub.textContent = car
      ? text("setting_beginner_home_sub", "{car} · {count} beginner settings", { car, count })
      : text("setting_beginner_home_sub_nocar", "{count} beginner settings", { count });
    sub.hidden = false;
  }

  function render(options = {}) {
    const box = document.getElementById("settingBeginner");
    const switchHost = document.getElementById("settingModeSwitch");
    const beginner = isBeginner();
    pageEl()?.classList.toggle("setting-beginner", beginner);
    if (switchHost) renderModeSwitch(switchHost);
    // Visibility of the search, the group list and this panel follows the page class in CSS (list_v2 sets display
    // on #groupList, which would win over a hidden attribute).
    if (!box || !beginner) return;
    renderPanel(box);
    syncHomeSubtitle();
    if (options.focus) box.querySelector(`[data-sb-focus="${CSS.escape(options.focus)}"]`)?.focus({ preventScroll: true });
  }

  // Called by the settings page after it draws the group list, and whenever the mode or a watched value changes.
  function sync() {
    render();
    if (isBeginner() && !values && !loadPromise) {
      loadValues().then(() => render(), () => render());
    }
  }

  async function setMode(next) {
    const mode = next === "expert" ? "expert" : "beginner";
    if (mode === settingsMode()) return;
    if (mode === "beginner") {
      // The beginner page is the home of the CarrotPilot tab: leave any open group.
      CURRENT_GROUP = null;
      CURRENT_SETTING_DETAIL = null;
    }
    try {
      await setWebSettingsByKeys({ [MODE_KEY]: mode });
    } catch (error) {
      showAppToast(error?.message || String(error), { tone: "error" });
    }
  }

  // ── actions ──

  function handleAction(button) {
    const act = button.dataset.sbAct;
    const name = button.dataset.sbName || "";
    if (act === "retry") {
      loadError = "";
      render();
      loadValues(true).then(() => render(), () => render());
      return;
    }
    if (!values) return;
    if (name === model.CURVE_PARAM && (act === "up" || act === "down")) {
      const next = model.nextCurveRate(values[name], act === "up" ? 1 : -1);
      if (next !== null) runWrite(name, () => write(name, next));
      return;
    }
    if (act === "curve-auto") {
      runWrite(model.CURVE_PARAM, () => write(model.CURVE_FIXED_PARAM, 0));
      return;
    }
    if (name === model.GAP_PARAMS[0] && (act === "up" || act === "down")) {
      const current = model.GAP_PARAMS.map((gap) => values[gap]);
      const next = model.shiftGapValues(current, act === "up" ? 1 : -1);
      if (!next) return;
      runWrite(name, async () => {
        for (let i = 0; i < model.GAP_PARAMS.length; i += 1) {
          if (num(current[i], NaN) !== next[i]) await write(model.GAP_PARAMS[i], next[i]);
        }
      });
      return;
    }
    const item = model.BEGINNER_SECTIONS.flatMap((section) => section.items).find((entry) => entry.name === name);
    if (!item) return;
    if (act === "pick") {
      const value = Number(button.dataset.sbValue);
      if (value !== num(values[name], NaN)) runWrite(name, () => write(name, value));
    } else if (act === "toggle") {
      runWrite(name, () => write(name, num(values[name], 0) > 0 ? 0 : 1));
    } else if (act === "up" || act === "down") {
      const next = model.nextStepperValue(item, values[name], act === "up" ? 1 : -1);
      if (next !== null) runWrite(name, () => write(name, next));
    }
  }

  document.addEventListener("click", (event) => {
    const modeButton = event.target.closest?.("#settingModeSwitch [data-sb-mode]");
    if (modeButton) {
      setMode(modeButton.dataset.sbMode);
      return;
    }
    const button = event.target.closest?.("#settingBeginner [data-sb-act]");
    if (button && !button.disabled) handleAction(button);
  });

  window.addEventListener("carrot:websettingschange", (event) => {
    const keys = event.detail?.keys || [event.detail?.key];
    if (!keys.includes(MODE_KEY)) return;
    if (CURRENT_PAGE === "setting" && typeof syncSettingViewportLayout === "function") {
      syncSettingViewportLayout({ animateChrome: false, animateItems: false }).catch(() => {});
    }
    sync();
  });

  // A value changed elsewhere (the expert page, a profile, the steering wheel buttons through the history refresh).
  window.addEventListener("carrot:paramchange", (event) => {
    const name = event.detail?.name;
    if (!values || !WATCHED.has(name)) return;
    values[name] = event.detail.value;
    if (isBeginner()) render();
  });

  window.addEventListener("carrot:paramsrestored", () => {
    values = null;
    if (isBeginner()) sync();
  });

  // The page reloads its values when it comes back to the settings tab, as the expert rows do.
  window.addEventListener("carrot:pagechange", () => {
    if (CURRENT_PAGE !== "setting" || !isBeginner()) return;
    loadValues(true).then(() => render(), () => render());
  });

  window.CarrotSettingBeginner = Object.freeze({ sync, isBeginner, setMode, render });
})();
