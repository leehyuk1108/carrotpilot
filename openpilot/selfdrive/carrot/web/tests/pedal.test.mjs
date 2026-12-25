import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");
const repo = (path) => readFileSync(new URL(`../../../../../${path}`, import.meta.url), "utf8");

function strings(language) {
  const context = { window: { CarrotTranslations: { packs: {}, register(name, pack) { this.packs[name] = pack; } } } };
  context.globalThis = context;
  vm.runInNewContext(read(`js/translations/${language}.js`), context);
  return context.window.CarrotTranslations.packs[language]?.strings || context.window.CarrotTranslations.packs[language];
}

function node() {
  const element = { textContent: "", hidden: false, disabled: false, dataset: {}, children: [], attributes: {},
    append(...items) { this.children.push(...items); }, replaceChildren(...items) { this.children = items; },
    setAttribute(name, value) { this.attributes[name] = value; } };
  element.all = () => [element, ...element.children.flatMap((child) => child.all())];
  element.words = () => element.all().map((item) => item.textContent).filter(Boolean).join("\n");
  return element;
}

function page(reply, { accept = true, language = "ko" } = {}) {
  const words = strings(language);
  const elements = new Map();
  const element = (id) => { if (!elements.has(id)) elements.set(id, node()); return elements.get(id); };
  const log = { posts: [], gets: [], timers: [], confirms: [], reply };
  const context = vm.createContext({
    CURRENT_PAGE: "tools", LANG: language, window: { addEventListener() {} },
    document: { hidden: false, addEventListener() {}, getElementById: element, createElement: () => node() },
    getUIText: (key, fallback = "", vars = null) => Object.entries(vars || {}).reduce((out, [k, v]) => out.replaceAll(`{${k}}`, String(v)), words[key] ?? fallback),
    setTimeout: (fn, ms) => { log.timers.push([fn, ms]); return log.timers.length; }, clearTimeout() {},
    getJson: async (url) => { log.gets.push(url); if (log.reply instanceof Error) throw log.reply; return log.reply; },
    requestJson: async (url, options) => { log.posts.push([url, options.headers["X-HL-CSRF"], JSON.parse(options.body)]); if (log.refuse) throw log.refuse; return { ok: true }; },
    appConfirm: async (message, options) => { log.confirms.push([message, options]); return accept; },
  });
  vm.runInContext(read("js/pages/pedal.js"), context);
  const settle = async () => { for (let i = 0; i < 20; i++) await null; };
  const button = () => element("pedalPanel").all().find((item) => item.onclick);
  return { context, element, log, settle, button };
}

const fitted = { ok: true, csrf: "token", connected: true, known: true, image: "bolt-2022", ready: "", live: { low: 305, high: 617, off: -1.1 }, job: null, record: null };

test("the section sits in Tools, hidden until a pedal is there", async () => {
  const html = read("index.html");
  assert.match(html, /<section id="pedalSetup"[^>]* hidden>/);
  assert.ok(html.indexOf("/js/generated/tools.js") > html.indexOf("/js/pages/pedal.js"));
  const without = page({ ...fitted, connected: false });
  await without.settle();
  assert.equal(without.element("pedalSetup").hidden, true);
  const having = page(fitted);
  await having.settle();
  assert.equal(having.element("pedalSetup").hidden, false);
  assert.equal(having.element("pedalSub").textContent, "연결됨");
});

test("every code and stage the comma can report has words in every language", () => {
  const flash = repo("openpilot/selfdrive/pandad/pedal_flash.py");
  const server = repo("openpilot/selfdrive/carrot/server/features/pedal.py");
  const codes = [...flash.matchAll(/PedalError\('([a-z-]+)'/g), ...flash.matchAll(/code='([a-z-]+)'/g), ...server.matchAll(/'code': '([a-z-]+)'/g),
    ...server.matchAll(/(?:return|else) '([a-z-]+)'/g), ...flash.matchAll(/'(rejected|silent)'/g)].map((m) => `error_${m[1].replaceAll("-", "_")}`);
  const stages = [...flash.matchAll(/(?:tell|report)\('([a-z]+)'/g)].map((m) => `stage_${m[1]}`);
  const images = [...flash.matchAll(/^ {2}'([a-z0-9-]+)': \{'file'/gm)].map((m) => `image_${m[1].replaceAll("-", "_")}`);
  const used = [...read("js/pages/pedal.js").matchAll(/(?:text|pedalText)\("([a-z_]+)"/g)].map((m) => m[1]);
  assert.ok(codes.length > 12 && stages.length >= 4 && images.length === 2 && used.length > 10);
  for (const language of ["ko", "en", "zh"]) {
    const words = strings(language);
    for (const key of [...codes, ...stages, ...images, ...used, "sensors_good", "sensors_bad", "flash", "flash_again", "next_power", "next_press", "next_drive"]) assert.ok(words[`pedal_${key}`], `${language} pedal_${key}`);
  }
});

test("flashing needs the popup and sends the image that was shown", async () => {
  const no = page(fitted, { accept: false });
  await no.settle(); no.context.togglePedal(); await no.settle();
  assert.equal(no.log.gets.at(-1), "/api/pedal");
  await no.button().onclick();
  assert.equal(no.log.posts.length, 0);
  const yes = page(fitted);
  await yes.settle(); yes.context.togglePedal(); await yes.settle();
  await yes.button().onclick();
  assert.deepEqual(JSON.parse(JSON.stringify(yes.log.posts)), [["/api/pedal", "token", { action: "flash", image: "bolt-2022", confirmed: true }]]);
  assert.match(yes.log.confirms[0][0], /보관하지 못해요/);
  const made = page({ ...fitted, calibration: { step: "done", touched: false, kept: [{ name: "ab", at: 1766640000 }] }, record: { image: "fitted", state: "done", checked: true, kept: "ab" } });
  await made.settle(); made.context.togglePedal(); await made.settle();
  await made.button().onclick();
  assert.match(made.log.confirms[0][0], /마지막으로 구운 것은 .*보관돼 있어요/);
  const same = page({ ...fitted, record: { image: "bolt-2022", state: "done" } });
  await same.settle(); same.context.togglePedal(); await same.settle();
  await same.button().onclick();
  assert.match(same.log.confirms[0][0], /검증된 펌웨어는 언제든/);
});

test("no flashing with the car off, while driving, or without firmware for the car", async () => {
  for (const [change, words] of [[{ ready: "off" }, "전원을 켜면"], [{ ready: "drive" }, "P에 세우고"], [{ ready: "engine" }, "시동을 끄고"]]) {
    const { context, element, settle, button } = page({ ...fitted, ...change });
    await settle(); context.togglePedal(); await settle();
    assert.equal(button().disabled, true);
    assert.ok(element("pedalPanel").words().includes(words));
  }
  for (const live of [fitted.live, null]) {
    const other = page({ ...fitted, live, image: null });
    await other.settle(); other.context.togglePedal(); await other.settle();
    assert.equal(other.button(), undefined);
    assert.equal(other.element("pedalSub").textContent, "검증된 펌웨어가 없습니다");
    assert.equal(other.element("pedalPanel").words(), "검증된 펌웨어가 없습니다");
  }
  const silent = page({ ...fitted, live: null, known: false, image: null, ready: "off" });
  await silent.settle(); silent.context.togglePedal(); await silent.settle();
  assert.equal(silent.button(), undefined);
  assert.ok(silent.element("pedalPanel").words().includes("전원을 켜면"));
});

test("progress, the end and a flash that was cut off", async () => {
  const busy = page({ ...fitted, job: { state: "running", stage: "write", percent: 42, updated: 1 } });
  await busy.settle(); busy.context.togglePedal(); await busy.settle();
  assert.equal(busy.element("pedalSub").textContent, "펌웨어를 굽는 중 · 42%");
  assert.equal(busy.button(), undefined);
  assert.equal(busy.log.timers.at(-1)[1], 700);
  const measuring = page({ ...fitted, image: null, calibration: { step: "measure", touched: true }, job: { state: "running", image: "measure", stage: "write", percent: 42, updated: 1 } });
  await measuring.settle();
  assert.equal(measuring.element("pedalSub").textContent, "캘리브레이션을 끝내지 않았어요. 주행하지 마세요 · 42%");
  const asked = page({ ...fitted, image: null, calibration: { step: "measure", touched: false }, job: { state: "running", image: "measure", stage: "waiting" } });
  await asked.settle();
  assert.match(asked.element("pedalSub").textContent, /주행하지 마세요/);
  const stuck = page({ ...fitted, image: null, calibration: { step: "raw_rest", touched: true }, job: { state: "error", image: "measure", code: "open" } });
  await stuck.settle();
  assert.match(stuck.element("pedalSub").textContent, /주행하지 마세요.*재부팅/);
  const done = page({ ...fitted, job: { state: "done", tracks: [616, 305] }, record: { image: "bolt-2022", state: "done" } });
  await done.settle(); done.context.togglePedal(); await done.settle();
  assert.ok(done.element("pedalPanel").words().includes("끝까지 천천히"));
  assert.equal(done.button().textContent, "다시 굽기");
  const unsaved = page({ ...fitted, job: { state: "done", tracks: [616, 305] }, record: { image: "bolt-2022", state: "unfinished" } });
  await unsaved.settle();
  assert.equal(unsaved.element("pedalSub").textContent, "펌웨어를 구웠어요");
  const open = page({ ...fitted, job: { state: "error", code: "open" }, record: { image: "bolt-2022", state: "unfinished" } });
  await open.settle();
  assert.match(open.element("pedalSub").textContent, /재부팅/);
  const cut = page({ ...fitted, live: null, job: { state: "error", code: "interrupted" }, record: { image: "bolt-2022", state: "unfinished" } });
  await cut.settle(); cut.context.togglePedal(); await cut.settle();
  assert.match(cut.element("pedalSub").textContent, /다시 구워/);
  assert.equal(cut.button().disabled, false);
});

test("sensors that disagree are called out", async () => {
  const { context, element, settle } = page({ ...fitted, live: { low: 366, high: 617, off: 18.6 } });
  await settle(); context.togglePedal(); await settle();
  assert.ok(element("pedalPanel").words().includes("주행하지 마세요"));
});

test("a car with a verified firmware offers both, and what was made before", async () => {
  const kept = [{ name: "bb", at: 1766640000 }, { name: "aa", at: 1766550000 }];
  const both = page({ ...fitted, calibration: { step: "done", touched: false, kept }, record: { image: "fitted", state: "done", checked: true, kept: "bb" } });
  const put = [];
  both.context.restorePedalCal = (...call) => put.push(call);
  await both.settle(); both.context.togglePedal(); await both.settle();
  assert.equal(both.element("pedalSub").textContent, "이 차에 맞춘 펌웨어를 구웠어요");
  assert.equal(both.element("pedalCalRow").hidden, false);
  assert.equal(both.element("btnPedalCal").textContent, "다시 캘리브레이션하기");
  const buttons = both.element("pedalPanel").all().filter((item) => item.onclick);
  assert.deepEqual(buttons.map((item) => item.textContent), ["펌웨어 굽기", "되돌리기", "되돌리기"]);      // nobody can read what is on it: even the last one
  assert.equal((both.element("pedalPanel").words().match(/마지막으로 구웠어요/g) || []).length, 1);
  buttons[2].onclick();
  assert.equal(put[0][0], "aa");
  const later = page({ ...fitted, calibration: { step: "done", touched: false, kept }, record: { image: "bolt-2022", state: "done" } });      // the verified one came after it
  await later.settle(); later.context.togglePedal(); await later.settle();
  assert.deepEqual(later.element("pedalPanel").all().filter((item) => item.onclick).map((item) => item.textContent), ["다시 굽기", "되돌리기", "되돌리기"]);
});
