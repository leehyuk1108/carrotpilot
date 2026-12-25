import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");
const repo = (path) => readFileSync(new URL(`../../../../../${path}`, import.meta.url), "utf8");
const SERVER = repo("openpilot/selfdrive/carrot/server/features/pedal_calibration.py");

function strings(language) {
  const context = { window: { CarrotTranslations: { packs: {}, register(name, pack) { this.packs[name] = pack; } } } };
  context.globalThis = context;
  vm.runInNewContext(read(`js/translations/${language}.js`), context);
  return context.window.CarrotTranslations.packs[language]?.strings || context.window.CarrotTranslations.packs[language];
}

function node() {
  const element = { textContent: "", innerHTML: "", hidden: false, disabled: false, open: false, dataset: {}, children: [], attributes: {}, listeners: {}, styles: {},
    style: { setProperty(name, value) { element.styles[name] = value; } }, querySelector: () => null,
    append(...items) { this.children.push(...items); }, replaceChildren(...items) { this.children = items; },
    setAttribute(name, value) { this.attributes[name] = value; }, addEventListener(name, fn) { this.listeners[name] = fn; },
    showModal() { this.open = true; }, close() { this.open = false; this.listeners.close?.(); } };
  return element;
}

const BASE = { ok: true, csrf: "token", index: 0, total: 20, confirm: false, busy: false, error: null, touched: false, codes: null, result: null, scanner: true, turn: 41 };
const at = (step, more = {}) => ({ ...BASE, step, index: STEPS.indexOf(step) + 1, confirm: CONFIRM.includes(step), ...more });
const names = (name) => [...SERVER.match(new RegExp(`^${name} = \\(([^)]*)\\)`, "m"))[1].matchAll(/'([a-z_]+)'/g)].map((m) => m[1]);
const STEPS = names("STEPS");
const CONFIRM = names("CONFIRM");

function page(reply, { language = "ko", accept = true } = {}) {
  const words = strings(language);
  const elements = new Map();
  const element = (id) => { if (!elements.has(id)) elements.set(id, node()); return elements.get(id); };
  const log = { posts: [], timers: [], confirms: [], alerts: [], refreshed: 0, reply };
  const context = vm.createContext({
    LANG: language, window: { addEventListener() {} }, navigator: {}, refreshPedal() { log.refreshed++; },
    document: { hidden: false, addEventListener() {}, getElementById: element, createElement: () => node() },
    pedalElement: (tag, className, text) => Object.assign(node(), { tag, textContent: text }),
    getUIText: (key, fallback = "", vars = null) => Object.entries(vars || {}).reduce((out, [k, v]) => out.replaceAll(`{${k}}`, String(v)), words[key] ?? fallback),
    setTimeout: (fn, ms) => { log.timers.push([fn, ms]); return log.timers.length; }, clearTimeout() {},
    getJson: async () => { if (log.reply instanceof Error) throw log.reply; return log.reply; },
    requestJson: async (url, options) => { log.posts.push([url, options.headers["X-HL-CSRF"], JSON.parse(options.body)]); if (log.refuse) throw log.refuse; return { ok: true }; },
  });
  context.appAlert = async (message) => { log.alerts.push(message); };
  context.appConfirm = async (message) => { log.confirms.push(message); return accept; };
  context.pedalText = (key, fallback, vars) => context.getUIText(`pedal_${key}`, fallback, vars);
  context.pedalErased = () => "erased";
  context.pedalDate = (at) => `date ${at}`;
  vm.runInContext(read("js/pages/pedal_calibration.js"), context);
  const settle = async () => { for (let i = 0; i < 20; i++) await null; };
  const open = async () => { await element("btnPedalCal").onclick(); await settle(); };
  const show = async (value) => { log.reply = value; await context.refreshPedalCal(); await settle(); };
  return { context, element, log, settle, open, show, text: (id) => element(id).textContent };
}

test("the page counts the same steps as the comma", async () => {
  assert.equal(STEPS.length, 20);
  const ui = page({ ...BASE, step: "intro" });
  assert.equal(vm.runInContext("PEDAL_CAL_GROUPS.reduce((sum, [, size]) => sum + size, 0)", ui.context), STEPS.length);
  await ui.open();
  assert.equal(ui.text("pedalCalCount"), "");
  assert.equal(ui.text("btnPedalCalNext"), "시작하기");
  await ui.show(at("stock_full", { busy: true, phase: "hold", press: 40, progress: 0.25 }));
  assert.equal(ui.text("pedalCalCount"), "7 / 20 단계");
  assert.equal(ui.text("pedalCalGroup"), "순정 페달 재기");
  assert.deepEqual(ui.element("pedalCalBar").children.map((part) => part.dataset.state).slice(5, 8), ["done", "now", ""]);
});

test("every step, code and phase the comma can report has words in every language", () => {
  const codes = new Set(["step", ...["openpilot/selfdrive/carrot/server/features/pedal_calibration.py", "openpilot/selfdrive/pandad/pedal_cal.py"]
    .flatMap((path) => [...repo(path).matchAll(/(?:CalError\(|self\.over\(|'code': |return )'([a-z_]+)'/g)].map((m) => m[1]))]);
  for (const line of SERVER.matchAll(/(?:CalError\((.*)\)|self\.over\(([^,]*), .*)$/gm)) for (const m of (line[1] || line[2]).matchAll(/'([a-z_]+)' (?:if|else)|else '([a-z_]+)'/g)) codes.add(m[1] || m[2]);
  for (const other of ["done", "fitted", "kept", "verified"]) codes.delete(other);  // a step, and what can be put back
  for (const code of ["pedal_there", "pedal_absent", "codes_other", "mismatch", "no_scanner", "slope", "paused", "lost", "unsteady"]) assert.ok(codes.has(code), code);
  const flash = [...repo("openpilot/selfdrive/pandad/pedal_flash.py").matchAll(/(?:PedalError\(|code=|return )'([a-z]+)'/g)].map((m) => m[1]);
  const phases = [...new Set([...SERVER.matchAll(/'phase': '([a-z]+)'/g)].map((m) => m[1]))].filter((phase) => phase !== "hold");
  for (const language of ["ko", "en", "zh"]) {
    const words = strings(language);
    for (const code of codes) assert.ok(words[`pedal_cal_error_${code}`] || words[`pedal_error_${code}`], `${language} ${code}`);
    for (const code of flash) assert.ok(words[`pedal_cal_error_${code}`] || words[`pedal_error_${code}`], `${language} ${code}`);
    for (const hint of ["lighter", "deeper", "again"]) assert.ok(words[`pedal_cal_hint_${hint}`], `${language} ${hint}`);
    for (const phase of phases) assert.ok(words[`pedal_cal_phase_${phase}`], `${language} ${phase}`);
    for (const key of [...STEPS.map((step) => step.split("_").at(-1)).filter((place) => ["rest", "full", "half"].includes(place)), ...STEPS.filter((step) => !/_(rest|full|half)$/.test(step) && step !== "off_pedal"), "intro", "done"]) {
      assert.ok(words[`pedal_cal_${key}_title`] && words[`pedal_cal_${key}_text`], `${language} ${key}`);
    }
    for (const key of ["check_rest", "check_full", "check_half"]) assert.ok(words[`pedal_cal_${key}_text`], `${language} ${key}`);
    for (const key of ["unplug_car", "unplug_pedal", "unplug_box", "refit_car", "refit_pedal", "refit_box", "intro_scanner", "intro_time", "intro_write", "intro_check", "intro_untried", "done_rest", "done_full", "measure_kept", "measure_verified",
      ...["prepare", "stock", "connect", "raw", "write", "check"].map((group) => `group_${group}`)]) assert.ok(words[`pedal_cal_${key}`], `${language} ${key}`);
    const literal = [...read("js/pages/pedal_calibration.js").matchAll(/pedalCalText\("([a-z_]+)"/g), ...read("js/pages/pedal.js").matchAll(/pedalText\("(cal_[a-z_]+)"/g)].map((m) => m[1].replace(/^cal_/, ""));
    for (const key of literal) assert.ok(words[`pedal_cal_${key}`], `${language} ${key}`);
  }
});

test("a step waits for its button, and then asks the comma for the next one", async () => {
  const ui = page(at("unplug"));
  await ui.open();
  assert.equal(ui.text("btnPedalCalNext"), "확인");
  ui.element("btnPedalCalNext").onclick();
  await ui.settle();
  assert.deepEqual(ui.log.posts, [["/api/pedal/calibration", "token", { action: "next", turn: 41 }]]);
  assert.deepEqual(ui.element("pedalCalList").children.map((line) => line.textContent), ["차에서 오는 커넥터를 빼세요", "가속페달에 꽂힌 커넥터를 빼세요", "하네스 박스로 가는 선을 빼세요"]);
  assert.equal(ui.element("pedalCalList").dataset.numbered, "true");
  await ui.show(at("off_pedal"));
  assert.deepEqual([ui.text("pedalCalTitle"), ui.element("pedalCalList").hidden], ["차 전원을 끄세요", true]);
  await ui.show(at("measure"));
  assert.equal(ui.text("btnPedalCalNext"), "굽기");
  assert.match(ui.text("pedalCalText"), /되돌릴 수 없어요/);
});

test("the picture follows the foot, and there is no button while it measures", async () => {
  const ui = page(at("stock_half", { busy: true, phase: "hold", press: 20, progress: 0 }));
  await ui.open();
  const scene = ui.element("pedalCalScene");
  assert.equal(ui.element("btnPedalCalNext").hidden, true);
  assert.deepEqual([scene.styles["--press"], scene.dataset.target, scene.dataset.move], ["0.2", "0.5", "down"]);
  await ui.show(at("stock_half", { busy: true, phase: "hold", press: 85, progress: 0, hint: "lighter" }));
  assert.deepEqual([scene.dataset.move, ui.text("pedalCalNote")], ["up", "조금만 떼세요"]);
  await ui.show(at("stock_half", { busy: true, phase: "hold", press: 50, progress: 0.7 }));
  assert.deepEqual([scene.dataset.move, ui.element("pedalCalRing").styles["--arc"]], ["", "70"]);
  await ui.show(at("check_half", { busy: true, phase: "release", press: 30, progress: 1 }));
  assert.equal(ui.text("pedalCalTitle"), "발을 떼세요");
  await ui.show(at("raw_full", { busy: true, phase: "release", press: 60, progress: 0.5, count: 1 }));
  assert.deepEqual([scene.dataset.move, scene.dataset.target, ui.text("pedalCalTitle")], ["up", "", "발을 떼세요"]);
  await ui.show(at("raw_full", { busy: true, phase: "hold", press: 0, progress: 0.5, count: 1 }));
  assert.equal(ui.text("pedalCalTitle"), "한 번 더 끝까지 밟으세요");
});

test("what went wrong is said, with a button that fits it", async () => {
  const ui = page(at("power_stock", { error: { code: "pedal_there" } }));
  await ui.open();
  assert.match(ui.text("pedalCalText"), /아직 연결돼 있어요/);
  assert.equal(ui.text("btnPedalCalNext"), "다시 확인");
  const press = async (value) => { await ui.show(value); ui.log.posts.length = 0; ui.element("btnPedalCalNext").onclick(); await ui.settle(); return ui.log.posts[0][2].action; };
  assert.equal(await press(at("power_stock", { error: { code: "pedal_there" } })), "next");
  assert.equal(await press(at("raw_full", { error: { code: "rest" } })), "again");
  assert.equal(await press(at("check_half", { error: { code: "mismatch", again: "measure" } })), "again");
  assert.equal(await press(at("codes", { error: { code: "codes_other" }, codes: ["P0420", "P2122"] })), "clear");
  assert.match(ui.text("pedalCalText"), /P0420, P2122/);
  assert.equal(ui.element("pedalCal").dataset.kind, "ready");
  assert.equal(await press(at("codes", { error: { code: "codes_back" }, codes: ["P2122"] })), "clear");
  assert.equal(await press(at("check_half", { error: { code: "codes_back", again: "codes" }, codes: ["P2138"] })), "again");
  assert.equal(ui.element("pedalCal").dataset.kind, "error");
  assert.equal(await press(at("measure", { error: { code: "interrupted" }, touched: true })), "write");
  assert.equal(ui.text("btnPedalCalNext"), "다시 굽기");
  ui.log.refuse = Object.assign(new Error("409"), { payload: { code: "running" } });
  ui.element("btnPedalCalNext").onclick();
  await ui.settle();
  assert.match(ui.text("pedalCalText"), /아직 진행 중/);
  ui.log.refuse = Object.assign(new Error("409"), { payload: { code: "step" } });   // another page was faster
  await ui.show(at("refit"));
  ui.element("btnPedalCalNext").onclick();
  await ui.settle();
  assert.deepEqual([ui.element("pedalCal").dataset.kind, ui.text("pedalCalTitle")], ["ready", "콤마 페달을 다시 꽂으세요"]);
});

test("what the comma refused is asked for again, and nothing else", async () => {
  const pending = { ...BASE, step: "power_pedal", index: 1, total: 6, restore: 5, confirm: true };      // another one was about to be put back
  for (const start of [pending, { ...BASE, step: "intro" }, { ...BASE, step: "done" }]) {
    const ui = page(start);
    ui.log.refuse = Object.assign(new Error("409"), { payload: { code: "storage" } });
    await ui.context.restorePedalCal("B", "어제");
    await ui.settle();
    assert.deepEqual([ui.element("pedalCal").dataset.kind, ui.text("btnPedalCalNext"), ui.text("pedalCalNote")], ["error", "다시 확인", ""]);
    assert.match(ui.text("pedalCalText"), /저장하지 못했어요/);
    ui.log.refuse = null;
    await ui.element("btnPedalCalNext").onclick();
    assert.deepEqual(ui.log.posts.map((post) => post[2]), Array(2).fill({ action: "restore", turn: 41, kept: "B" }));
    ui.log.refuse = Object.assign(new Error("409"), { payload: { code: "backup" } });
    await ui.context.restorePedalCal("C", "어제");
    ui.log.posts.length = 0;
    await ui.element("btnPedalCalNext").onclick();
    assert.deepEqual([ui.log.posts, ui.element("pedalCal").open], [[], false]);
  }
  const ui = page(pending);
  ui.log.refuse = Object.assign(new Error("409"), { payload: { code: "running" } });
  await ui.context.restorePedalCal("B", "어제");
  await ui.settle();
  await ui.show({ ...pending, turn: 42 });      // meanwhile it went on: this button is for what the page shows
  assert.deepEqual([ui.text("btnPedalCalNext"), /date 5.*지워져요/.test(ui.text("pedalCalNote"))], ["굽기", true]);
});

test("a refusal that comes late says nothing about the page that is shown by then", async () => {
  const pending = { ...BASE, step: "power_pedal", index: 1, total: 6, restore: 5, confirm: true };
  for (const reopen of [false, true]) {
    const ui = page(pending);
    await ui.open();
    let refuse;
    const post = ui.context.requestJson;
    ui.context.requestJson = (url, options) => { post(url, options); return new Promise((_, reject) => { refuse = () => reject(Object.assign(new Error("409"), { payload: { code: "storage" } })); }); };
    const pressed = ui.element("btnPedalCalNext").onclick();
    if (reopen) {
      ui.element("btnPedalCalClose").onclick();
      ui.log.reply = { ...pending, turn: 43, step: "check_rest", confirm: false, error: { code: "replug" } };
      ui.element("btnPedalCal").onclick();   // waits for what was pressed
    } else await ui.show({ ...pending, turn: 43, step: "check_rest", confirm: false, error: { code: "replug" } });
    refuse();
    await pressed;
    await ui.settle();
    await ui.settle();
    assert.deepEqual([ui.text("pedalCalTitle"), ui.text("btnPedalCalNext")], ["방금 구운 콤마 페달 그대로인가요?", "네, 그대로예요"]);
    ui.context.requestJson = post;
    await ui.element("btnPedalCalNext").onclick();
    assert.deepEqual(ui.log.posts.map((sent) => sent[2]), [{ action: "write", turn: 41 }, { action: "yes", turn: 43 }]);
  }
});

test("a button that flashes says so again after it was refused", async () => {
  for (const [step, words] of [[at("measure"), /지워지고 여기서는 되돌릴 수 없어요/], [{ ...BASE, step: "power_pedal", index: 1, total: 6, restore: 5, confirm: true }, /date 5.*지워져요/]]) {
    const ui = page(step);
    await ui.open();
    ui.log.refuse = Object.assign(new Error("409"), { payload: { code: "storage" } });
    await ui.element("btnPedalCalNext").onclick();
    await ui.settle();
    assert.match(ui.text("pedalCalText"), /저장하지 못했어요/);
    assert.match(ui.text("pedalCalNote"), words);
    assert.equal(ui.text("btnPedalCalNext"), "다시 굽기");
    await ui.element("btnPedalCalNext").onclick();
    assert.deepEqual(ui.log.posts.map((post) => post[2].action), ["write", "write"]);
  }
});

test("a look from before is not shown any more", async () => {
  const old = { ...BASE, step: "power_pedal", index: 1, total: 6, restore: 5, confirm: true };
  const now = { ...old, step: "fitted", index: 2, confirm: false, busy: true, phase: "flash", touched: true, turn: 43 };
  for (const how of ["reopen", "press"]) {
    const ui = page(old);
    await ui.open();
    const get = ui.context.getJson;
    let answer;
    ui.context.getJson = () => new Promise((resolve) => { answer = resolve; });
    const look = ui.context.refreshPedalCal();
    ui.context.getJson = get;
    ui.log.reply = now;
    if (how === "reopen") {
      ui.element("btnPedalCalClose").onclick();
      await ui.open();
    } else await ui.element("btnPedalCalNext").onclick();
    await ui.settle();
    answer(old);
    await look;
    await ui.settle();
    assert.deepEqual([ui.text("pedalCalTitle"), ui.element("pedalCalWarn").hidden, ui.element("btnPedalCalNext").hidden], ["굽는 중이에요", false, true]);
  }
});

test("of two presses only the later one opens it", async () => {
  const late = { ...BASE, step: "power_pedal", index: 1, total: 6, restore: 5, confirm: true, turn: 41 };
  const now = { ...late, restore: 6, turn: 42 };
  const ui = page(late);
  const get = ui.context.getJson;
  let answer;
  ui.context.getJson = () => new Promise((resolve) => { answer = resolve; });
  const first = ui.context.restorePedalCal("A", "date 5");
  await ui.settle();
  ui.context.getJson = get;
  ui.log.reply = now;
  await ui.context.restorePedalCal("B", "date 6");
  await ui.settle();
  answer(late);
  await first;
  await ui.settle();
  assert.match(ui.text("pedalCalNote"), /date 6/);
  assert.deepEqual(ui.log.posts.map((post) => post[2].kept), ["B"]);
});

test("what was pressed before counts first when another one is put back", async () => {
  const ui = page({ ...BASE, step: "intro" });
  const { requestJson } = ui.context;
  const answers = [];
  ui.context.requestJson = (url, options) => new Promise((resolve) => {
    answers.push(() => {
      ui.log.reply = { ...BASE, step: "power_pedal", index: 1, total: 6, confirm: true, turn: ui.log.reply.turn + 1, restore: JSON.parse(options.body).kept };
      resolve(requestJson(url, options));
    });
  });
  const wait = async () => { for (let time = 0; time < 5; time++) await ui.settle(); };
  ui.context.restorePedalCal("A", "");
  await wait();
  ui.element("btnPedalCalClose").onclick();
  ui.context.restorePedalCal("B", "");
  await wait();
  assert.equal(answers.length, 1);
  answers[0]();
  await wait();
  assert.equal(answers.length, 2);
  answers[1]();
  await wait();
  assert.deepEqual(ui.log.posts.map((post) => [post[2].kept, post[2].turn]), [["A", 41], ["B", 42]]);
  assert.match(ui.text("pedalCalNote"), /date B/);
  assert.equal(ui.element("btnPedalCalNext").disabled, false);
});

test("when nobody knows whether the chosen one is put back, it has to be chosen again", async () => {
  const words = "되돌리기가 시작되지 않았을 수 있어요. 되돌릴 펌웨어를 다시 골라 주세요.";
  const A = { ...BASE, step: "power_pedal", index: 1, total: 6, confirm: true, turn: 42, restore: "A" };
  for (const how of ["late", "no answer", "no words", "other words", "empty", "closed", "chosen again", "retry"]) {
    const ui = page({ ...BASE, step: "intro" });
    const { requestJson } = ui.context;
    const refusal = (code) => Object.assign(new Error("409"), code ? { payload: { code } } : {});
    let refuse;
    ui.context.requestJson = async (url, options) => {
      await requestJson(url, options);
      if (how === "retry" && !refuse) { refuse = () => {}; throw refusal("storage"); }
      ui.log.reply = A;
      if (how === "chosen again" && refuse) return { ok: true };
      if (how === "no words") throw Object.assign(new Error("502"), { payload: { ok: false, error: "Bad Gateway", error_code: "INVALID_JSON_RESPONSE" } });
      if (how === "other words") throw Object.assign(new Error("502"), { payload: { ok: false, code: "bad_gateway" } });
      if (how === "empty") return {};
      return new Promise((_, reject) => { refuse = () => reject(refusal(how === "no answer" ? "" : "step")); });
    };
    const first = ui.context.restorePedalCal("B", "");
    await ui.settle();
    let second;
    if (how === "retry") {
      assert.equal(ui.text("btnPedalCalNext"), "다시 확인");
      second = ui.element("btnPedalCalNext").onclick();
      await ui.settle();
    }
    if (how === "closed" || how === "chosen again") ui.element("btnPedalCalClose").onclick();
    if (how === "chosen again") second = ui.context.restorePedalCal("C", "");
    refuse?.();
    await Promise.all([first, second]);
    await ui.settle();
    assert.equal(ui.element("pedalCal").open, how === "chosen again", how);
    assert.deepEqual(ui.log.alerts, how === "closed" || how === "chosen again" ? [] : [words], how);
    assert.deepEqual(ui.log.posts.map((post) => post[2].kept), { "chosen again": ["B", "C"], retry: ["B", "B"] }[how] || ["B"]);
  }
});

test("nobody drives while it may be written, however little the comma says", async () => {
  const back = { ...BASE, step: "power_pedal", index: 1, total: 6, confirm: true, restore: 5 };
  for (const [value, busy] of [[back, false], [{ ...BASE, step: "measure", confirm: true }, false], [{ ...back, confirm: false, busy: true }, true]]) {
    const ui = page(value);
    await ui.context.openPedalCal();
    await ui.settle();
    assert.equal(ui.element("pedalCalWarn").hidden, !busy);
    const get = ui.context.getJson;
    ui.context.getJson = async () => { throw new Error("gone"); };
    if (!busy) await ui.element("btnPedalCalNext").onclick();
    for (let i = 0; i < 4; i += 1) await ui.context.refreshPedalCal();
    assert.equal(ui.element("pedalCalWarn").hidden, false);
    ui.context.getJson = get;
    await ui.show({ ...value, turn: value.turn + 1, confirm: true, busy: false });   // it says itself that nothing was
    assert.equal(ui.element("pedalCalWarn").hidden, true);
  }
});

test("nobody drives after an answer that says nothing about the flash", async () => {
  const value = { ...BASE, step: "power_pedal", index: 1, total: 6, confirm: true, restore: 5 };
  const answers = [[{ ok: false, error: "{", error_code: "INVALID_JSON_RESPONSE" }, false], [{}, false], [null, false], [{ ok: false, code: "storage" }, true]];
  for (const [payload, hidden] of answers) {
    const ui = page(value);
    await ui.context.openPedalCal();
    await ui.settle();
    ui.context.getJson = async () => { throw new Error("gone"); };
    ui.log.refuse = Object.assign(new Error("502"), { payload });
    await ui.element("btnPedalCalNext").onclick();
    for (let i = 0; i < 4; i += 1) await ui.context.refreshPedalCal();
    assert.equal(ui.element("pedalCalWarn").hidden, hidden, JSON.stringify(payload));
    ui.log.refuse = null;
    await ui.element("btnPedalCalRestart").onclick();      // nor by another button, before the comma says more
    assert.equal(ui.element("pedalCalWarn").hidden, hidden);
  }
});

test("what the comma said before the flash does not take the warning away", async () => {
  for (const value of [{ ...BASE, step: "power_pedal", index: 1, total: 6, confirm: true, restore: 5 }, { ...BASE, step: "measure", confirm: true }]) {
    for (const late of [true, false]) {
      const ui = page(value);
      await ui.context.openPedalCal();
      await ui.settle();
      const warned = () => !ui.element("pedalCalWarn").hidden;
      const get = ui.context.getJson;
      const gone = async () => { throw new Error("gone"); };
      if (late) {                                    // a look began before the comma took it, and nothing came after that
        let answer;
        ui.context.requestJson = () => new Promise((resolve) => { answer = () => resolve({ ok: true }); });
        const pressed = ui.element("btnPedalCalNext").onclick();
        await ui.context.refreshPedalCal();
        assert.equal(warned(), true);
        ui.context.getJson = gone;
        answer();
        await pressed;
      } else {                                       // it took the first one, but only the second one was answered
        ui.context.getJson = gone;
        ui.log.refuse = new Error("lost");
        await ui.element("btnPedalCalNext").onclick();
        ui.log.refuse = Object.assign(new Error("409"), { payload: { ok: false, code: "step" } });
        await ui.element("btnPedalCalNext").onclick();
      }
      for (let i = 0; i < 4; i += 1) {
        assert.equal(warned(), true);
        await ui.context.refreshPedalCal();
      }
      ui.context.getJson = get;
      await ui.show({ ...value, turn: value.turn + 1 });
      assert.equal(warned(), false);
    }
  }
});

test("a button does not come back before the comma says what it is for now", async () => {
  const A = { ...BASE, step: "power_pedal", index: 1, total: 6, confirm: true, restore: 5 };
  const ui = page(A);
  const get = ui.context.getJson;
  let asked = 0;
  ui.context.getJson = async (url) => asked++ ? {} : get(url);   // it took B, and what comes next does not say so
  await ui.context.restorePedalCal("B", "");
  await ui.settle();
  assert.equal(ui.log.posts.length, 1);
  assert.equal(ui.element("pedalCal").open, true);
  assert.equal(ui.element("btnPedalCalNext").disabled, true);
  ui.context.getJson = get;
  await ui.show({ ...A, restore: 6, turn: 42 });
  assert.equal(ui.element("btnPedalCalNext").disabled, false);
});

test("a comma that does not even open the page for the chosen one is told", async () => {
  for (const reply of [new Error("502"), {}, { ok: true }, { ok: true, step: "intro" }]) {
    const ui = page(reply);
    await ui.context.restorePedalCal("B", "");
    assert.equal(ui.element("pedalCal").open, false);
    assert.equal(ui.log.posts.length, 0);
    assert.equal(ui.log.alerts.length, 1);
  }
});

test("whatever goes wrong, a button that flashes says what it erases, or does nothing", async () => {
  const broken = page(at("measure", { error: { code: "storage" } }));
  await broken.open();
  assert.equal(broken.text("btnPedalCalNext"), "다시 굽기");
  assert.match(broken.text("pedalCalNote"), /지워지고/);
  await broken.show(at("measure", { touched: true, error: { code: "silent" } }));
  assert.match(broken.text("pedalCalNote"), /콤마 페달을 뺀 다음[^]*지워지고/);
  await broken.show({ ...BASE, step: "power_pedal", index: 1, total: 6, restore: 5, confirm: true, touched: true, error: { code: "pedal_absent" } });
  assert.match(broken.text("pedalCalNote"), /콤마 페달을 뺀 다음[^]*date 5.*지워져요/);
  for (const refused of [false, true]) {
    const ui = page({ ...BASE, step: "power_pedal", index: 1, total: 6, restore: 5, confirm: true });
    await ui.open();
    if (refused) {
      ui.log.refuse = Object.assign(new Error("409"), { payload: { code: "storage" } });
      await ui.element("btnPedalCalNext").onclick();
      await ui.settle();
    }
    assert.equal(ui.element("btnPedalCalNext").disabled, false);
    for (let time = 0; time < 3; time++) await ui.show(new Error("timeout"));
    assert.equal(ui.element("btnPedalCalNext").disabled, true);
  }
});

test("the question whether it is the same pedal stays when the answer could not be saved", async () => {
  const ui = page(at("check_rest", { error: { code: "replug" }, touched: true }));
  await ui.open();
  ui.log.refuse = Object.assign(new Error("409"), { payload: { code: "storage" } });
  await ui.element("btnPedalCalNext").onclick();
  await ui.settle();
  assert.equal(ui.text("pedalCalTitle"), "방금 구운 콤마 페달 그대로인가요?");
  assert.match(ui.text("pedalCalNote"), /저장하지 못했어요/);
  assert.deepEqual([ui.text("btnPedalCalNext"), ui.element("btnPedalCalRestart").hidden], ["네, 그대로예요", false]);
  await ui.element("btnPedalCalNext").onclick();
  assert.deepEqual(ui.log.posts.map((post) => post[2].action), ["yes", "yes"]);
});

test("another firmware meanwhile is not erased without a word, and which pedal it is is a question", async () => {
  const ui = page(at("check_rest", { error: { code: "replaced", again: "power_pedal" } }));
  await ui.open();
  assert.match(ui.text("pedalCalText"), /그대로 쓰려면 이 창을 닫으세요.*지우고 다시 구워요/);
  assert.deepEqual([ui.element("pedalCal").dataset.kind, ui.text("btnPedalCalNext")], ["ready", "이어서 하기"]);
  await ui.show(at("check_rest", { error: { code: "replug" } }));
  assert.deepEqual([ui.element("pedalCal").dataset.kind, ui.text("pedalCalTitle"), ui.text("btnPedalCalNext"), ui.element("btnPedalCalRestart").hidden],
    ["ready", "방금 구운 콤마 페달 그대로인가요?", "네, 그대로예요", false]);
});

test("whether the pedal is really out is a question", async () => {
  const ui = page(at("stock_rest", { error: { code: "same" } }));
  await ui.open();
  assert.deepEqual([ui.element("pedalCal").dataset.kind, ui.text("pedalCalTitle"), ui.text("btnPedalCalNext")], ["ready", "콤마 페달이 완전히 빠졌나요?", "네, 완전히 뺐어요"]);
  assert.match(ui.text("pedalCalText"), /손에 있는지/);
  await ui.show(at("power_pedal", { error: { code: "same_back" } }));
  assert.deepEqual([ui.element("pedalCal").dataset.kind, ui.text("btnPedalCalNext"), ui.element("btnPedalCalRestart").hidden], ["ready", "네, 빠져 있었어요", false]);
});

test("a pedal on which nothing runs leaves the way back to the car's own", async () => {
  const ui = page(at("measure", { touched: true, error: { code: "silent" } }));
  await ui.open();
  for (const code of ["silent", "rejected", "absent", "pedal_absent"]) {
    await ui.show(at("measure", { touched: true, error: { code } }));
    assert.match(ui.text("pedalCalNote"), /콤마 페달을 뺀 다음.*바로 꽂으세요/, code);
  }
  await ui.show(at("measure", { touched: false, error: { code: "bootloader" } }));
  assert.doesNotMatch(ui.text("pedalCalNote"), /콤마 페달을 뺀 다음/);
});

test("a pedal of a new kind is only measured once more", async () => {
  const ui = page(at("raw_half", { touched: true, error: { code: "new_pedal", again: "raw_rest" } }));
  await ui.open();
  assert.deepEqual([ui.element("pedalCal").dataset.kind, ui.text("pedalCalTitle"), ui.text("btnPedalCalNext"), ui.element("btnPedalCalRestart").hidden], ["ready", "한 번 더 잴게요", "다시 재기", false]);
  assert.equal(ui.element("pedalCalWarn").hidden, false);
});

test("from the first flash to the end it says not to drive", async () => {
  const ui = page(at("measure"));
  await ui.open();
  assert.equal(ui.element("pedalCalWarn").hidden, true);
  for (const value of [at("measure", { busy: true, phase: "flash", percent: 20 }), at("raw_full", { busy: true, phase: "hold" }), at("codes", { error: { code: "codes_other" }, codes: ["P0420"] })]) {
    await ui.show({ ...value, touched: true });
    assert.deepEqual([ui.element("pedalCalWarn").hidden, ui.text("pedalCalWarn")], [false, "다 끝날 때까지 주행하지 마세요"]);
  }
  await ui.show({ ...BASE, step: "done" });
  assert.equal(ui.element("pedalCalWarn").hidden, true);
});

test("a comma that goes off with the car leaves the rest on the page", async () => {
  const ui = page(at("off"));
  await ui.open();
  for (let i = 0; i < 3; i++) await ui.show(new Error("gone"));
  assert.equal(ui.text("pedalCalTitle"), "콤마와 연결이 끊겼어요");
  assert.match(ui.text("pedalCalText"), /계기판이 아직 켜져 있으면/);   // it may be the Wi-Fi
  assert.deepEqual(ui.element("pedalCalList").children.map((line) => line.textContent),
    ["차에서 오는 커넥터를 빼세요", "가속페달에 꽂힌 커넥터를 빼세요", "하네스 박스로 가는 선을 빼세요", "순정 커넥터를 바로 꽂으세요", "브레이크를 밟지 말고 시동 버튼을 꾹 눌러 전원만 켜세요"]);
  assert.equal(ui.element("btnPedalCalNext").hidden, true);
  await ui.show(at("off", { error: { code: "still_on" } }));
  for (let i = 0; i < 3; i++) await ui.show(new Error("gone"));
  assert.match(ui.text("pedalCalText"), /아직 켜져 있어요/);
  assert.match(ui.text("pedalCalNote"), /연결이 끊겼어요/);
  await ui.show(at("power_stock"));
  assert.deepEqual([ui.text("pedalCalTitle"), ui.element("btnPedalCalNext").hidden], ["다시 전원만 켜세요", false]);
  for (let i = 0; i < 3; i++) await ui.show(new Error("gone"));
  assert.match(ui.text("pedalCalNote"), /연결이 끊겼어요/);
});

test("without a scanner it does not start, and it says where to connect one", async () => {
  const ui = page({ ...BASE, step: "intro", scanner: false });
  await ui.open();
  assert.equal(ui.element("btnPedalCalNext").disabled, true);
  assert.match(ui.text("pedalCalNote"), /OBD 스캐너를 연결/);
});

test("done says so, closing it refreshes the card, and opening it again starts over", async () => {
  const ui = page(at("codes", { busy: true, phase: "codes" }));
  await ui.open();
  await ui.show({ ...BASE, step: "done", codes: ["P0420"], result: { stock: { rest: { high: 48 }, full: { high: 211 } }, check: { rest: { high: 48 }, full: { high: 210 } } } });
  assert.equal(ui.text("pedalCalTitle"), "다 맞췄어요");
  assert.match(ui.text("pedalCalNote"), /P0420/);
  assert.deepEqual(ui.element("pedalCalList").children.map((line) => line.textContent), ["발 뗐을 때: 순정 0.94 V, 지금 0.94 V", "끝까지 밟았을 때: 순정 4.14 V, 지금 4.12 V"]);
  ui.element("btnPedalCalNext").onclick();
  assert.equal(ui.element("pedalCal").open, false);
  assert.equal(ui.log.refreshed, 1);
  await ui.open();
  assert.equal(ui.text("btnPedalCalNext"), "시작하기");
  ui.element("btnPedalCalNext").onclick();
  await ui.settle();
  assert.deepEqual(ui.log.posts.at(-1)[2], { action: "start", turn: 41 });
});

test("after the flash the same presses say what they are for", async () => {
  const ui = page(at("check_full", { busy: true, phase: "hold", press: 0, progress: 0, count: 0 }));
  await ui.open();
  assert.deepEqual([ui.text("pedalCalGroup"), ui.text("pedalCalTitle")], ["잘 되는지 확인", "끝까지 밟으세요"]);
  assert.match(ui.text("pedalCalText"), /순정과 똑같이/);
});

test("the pictures are SF Symbols the page has", () => {
  const source = read("js/pages/pedal_calibration.js");
  const ui = page({ ...BASE, step: "intro" });
  const have = vm.runInContext("Object.keys(PEDAL_CAL_SF)", ui.context);
  const used = [...source.matchAll(/pedalCalSymbol\("([0-9a-z.]+)"/g)].map((m) => m[1]);
  assert.deepEqual([...have].sort(), [...new Set(used)].sort());
});

test("the end says to drive off gently, and the warning is gone", async () => {
  const ui = page(at("codes", { busy: true, phase: "codes" }));
  await ui.open();
  await ui.show({ ...BASE, step: "done" });
  assert.match(ui.text("pedalCalText"), /출발하세요/);
  assert.equal(ui.element("pedalCalWarn").hidden, true);
});

test("before the erase it says what can be put back", async () => {
  const ui = page(at("measure"));
  await ui.open();
  for (const [back, words] of [["", /되돌릴 수 없어요/], ["verified", /검증된 펌웨어를 다시 구우면/], ["kept", /마지막으로 구운 것은 보관돼/]]) {
    await ui.show(at("measure", { back }));
    assert.match(ui.text("pedalCalText"), words);
    assert.match(ui.text("pedalCalText"), /주행하지 마세요/);
  }
});

test("putting one back asks first, and then shows only the steps that are left", async () => {
  const no = page({ ...BASE, step: "done" }, { accept: false });
  await no.context.restorePedalCal("ab", "어제");
  assert.deepEqual([no.log.posts, no.element("pedalCal").open], [[], false]);
  const ui = page({ ...BASE, step: "done" });
  await ui.context.restorePedalCal("ab", "어제");
  await ui.settle();
  assert.match(ui.log.confirms[0], /^어제에 이 차에 맞춰 만든[^]*erased[^]*바닥까지[^]*주행하지 마세요/);
  assert.deepEqual(ui.log.posts, [["/api/pedal/calibration", "token", { action: "restore", turn: 41, kept: "ab" }]]);
  const RESTORE = ["power_pedal", "fitted", ...STEPS.slice(-4)];
  assert.match(SERVER, /^RESTORE = \('power_pedal', 'fitted', \*STEPS\[-4:\]\)/m);
  assert.equal(vm.runInContext("PEDAL_CAL_RESTORE.reduce((sum, [, size]) => sum + size, 0)", ui.context), RESTORE.length);
  await ui.show({ ...BASE, step: "power_pedal", index: 1, total: 6, restore: 5, confirm: true });
  assert.deepEqual([ui.text("pedalCalTitle"), ui.text("pedalCalGroup"), ui.text("pedalCalCount"), ui.text("btnPedalCalNext")], ["시동은 끄고 전원만 켜세요", "콤마 페달 연결", "1 / 6 단계", "굽기"]);
  assert.match(ui.text("pedalCalNote"), /date 5에 만든 펌웨어를 구워요.*지워져요/);      // also when it is opened again later
  ui.log.posts.length = 0;
  await ui.element("btnPedalCalNext").onclick();
  await ui.settle();
  assert.equal(ui.log.posts[0][2].action, "write");
  await ui.show({ ...BASE, step: "power_pedal", index: 1, total: 6, restore: 5, confirm: true, error: { code: "engine" } });
  assert.deepEqual([ui.text("btnPedalCalNext"), /date 5.*지워져요/.test(ui.text("pedalCalNote"))], ["다시 굽기", true]);
  await ui.show({ ...BASE, step: "fitted", index: 2, total: 6, restore: 5, busy: true, phase: "flash" });
  assert.equal(ui.text("pedalCalGroup"), "펌웨어 굽기");
  await ui.show({ ...BASE, step: "check_full", index: 5, total: 6, restore: 5, busy: true, phase: "hold" });
  assert.deepEqual([ui.text("pedalCalGroup"), ui.element("pedalCalBar").children.length], ["잘 되는지 확인", 6]);
});
