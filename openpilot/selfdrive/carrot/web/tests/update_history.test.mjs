import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");

function strings(language) {
  const context = { window: { CarrotTranslations: { packs: {}, register(name, pack) { this.packs[name] = pack; } } } };
  context.globalThis = context;
  vm.runInNewContext(read(`js/translations/${language}.js`), context);
  return context.window.CarrotTranslations.packs[language]?.strings || context.window.CarrotTranslations.packs[language];
}

function node(tag = "") {
  const element = { tag, textContent: "", hidden: false, open: undefined, dataset: {}, children: [], attributes: {},
    append(...items) { this.children.push(...items); }, replaceChildren(...items) { this.children = items; element.built = (element.built || 0) + 1; },
    setAttribute(name, value) { this.attributes[name] = value; } };
  element.all = () => [element, ...element.children.flatMap((child) => child.all())];
  element.words = () => element.all().map((item) => item.textContent).filter(Boolean).join("\n");
  return element;
}

function page({ language = "ko", replies = [] } = {}) {
  const words = strings(language);
  const elements = new Map();
  const element = (id) => { if (!elements.has(id)) elements.set(id, node()); return elements.get(id); };
  const gets = [];
  const context = vm.createContext({
    LANG: language, console, Intl, Date, window: { addEventListener() {} },
    document: { getElementById: element, createElement: node },
    getUIText: (key, fallback = "", vars = null) => Object.entries(vars || {}).reduce((out, [k, v]) => out.replaceAll(`{${k}}`, String(v)), words[key] ?? fallback),
    getJson: async (url) => { gets.push(url); const reply = replies.shift(); if (reply instanceof Error) throw reply; return { ok: true, updates: reply }; },
  });
  vm.runInContext(read("js/pages/update_history.js"), context);
  const settle = async () => { for (let i = 0; i < 20; i++) await null; };
  const press = async (id) => { element(`${id}Row`).onclick(); await settle(); };
  return { context, element, gets, settle, press, words };
}

const now = Math.floor(new Date(new Date().getFullYear(), 5, 3, 14, 7).getTime() / 1000);
const notes = (items = [], undescribed = 0, commits = items.length + undescribed) => ({ items, more_items: 0, undescribed: [], undescribed_count: undescribed, commits });
const updates = [
  { time: now, from: "4bde7817", to: "33956d42", branch: null, notes: notes([{ ko: "화면이 좋아졌어요", en: "Better screen" }, { ko: "소리를 없앴어요", en: "" }], 3) },
  { time: now - 86400, from: "aaaaaaaa", to: "4bde7817", branch: null, notes: notes([], 0, 0) },
  { time: now - 2 * 86400, from: "bbbbbbbb", to: "aaaaaaaa", branch: "carrot-wip", notes: notes([], 2) },
  { time: now - 3 * 86400, from: null, to: "bbbbbbbb", branch: null, notes: null },
];

test("both rows sit under what they tell about, with their script before the bundle", () => {
  const html = read("index.html");
  const order = ['id="btnGitPull"', 'id="gitPullNotes"', 'id="updateHistoryRow"', 'id="updateHistoryPanel"', 'id="btnGitSync"',
    'id="btnJetsonUpdate"', 'id="jetsonHistoryRow"', 'id="jetsonHistoryPanel"', 'id="btnJetsonLink"', "/js/pages/update_history.js", "/js/pages/jetson_setup.js", "/js/generated/tools.js"];
  const places = order.map((part) => html.indexOf(part));
  assert.ok(places.every((place, index) => place > 0 && (!index || place > places[index - 1])), JSON.stringify(places));
  assert.ok(html.includes('/css/pages/update_history.css'));
  assert.ok(read("src/features/tools/runtime.js").includes('setUpdateHistoryTime?.("comma"'));
});

test("the row shows the time at once and asks for the list only when it is opened", async () => {
  const { context, element, gets, press } = page({ replies: [updates] });
  context.setUpdateHistoryTime("comma", NaN);
  assert.equal(element("updateHistoryRow").hidden, true);
  context.setUpdateHistoryTime("comma", now);
  assert.equal(element("updateHistoryRow").hidden, false);
  assert.equal(element("updateHistoryLabel").textContent, "업데이트 내역");
  assert.match(element("updateHistorySub").textContent, /^마지막 업데이트 6월 3일 14:07$/);
  assert.deepEqual([gets.length, element("updateHistoryPanel").hidden], [0, true]);
  await press("updateHistory");
  const panel = element("updateHistoryPanel");
  assert.deepEqual(gets, ["/api/tools/update_history"]);
  assert.equal(panel.children.length, 4);
  assert.deepEqual(panel.children.map((item) => item.open), [true, false, false, false]);
  const told = panel.children.map((item) => item.words());
  assert.match(told[0], /6월 3일 14:07\n4bde781 → 33956d4\n화면이 좋아졌어요\n소리를 없앴어요\n설명 없는 변경 3개/);
  assert.match(told[1], /이전 버전으로 되돌림/);
  assert.match(told[2], /carrot-wip 브랜치로 바꿈 · 설명 없는 변경 2개/);
  assert.match(told[3], /\nbbbbbbb\n처음 설치/);

  const built = panel.built;
  context.setUpdateHistoryTime("comma", now);
  assert.equal(panel.built, built, "a look at the page must not close what was opened");
  await press("updateHistory");
  await press("updateHistory");
  assert.equal(gets.length, 1);
});

test("a new update is read again, and a failed look is tried again on the next press", async () => {
  const { context, element, gets, press, settle } = page({ replies: [new Error("x"), updates.slice(1), updates] });
  context.setUpdateHistoryTime("jetson", now - 86400);
  await press("jetsonHistory");
  assert.equal(element("jetsonHistoryPanel").words(), "내역을 읽지 못했어요");
  await press("jetsonHistory");
  await press("jetsonHistory");
  assert.equal(element("jetsonHistoryPanel").children.length, 3);
  assert.match(element("jetsonHistoryPanel").words(), /젯슨 화면에는 달라진 점이 없어요[^]*그 전 버전은 알 수 없어요/);
  context.setUpdateHistoryTime("jetson", now);
  await settle();
  assert.equal(element("jetsonHistoryPanel").children.length, 4);
  assert.deepEqual(gets, Array(3).fill("/api/jetson/setup/history"));
  context.setUpdateHistoryTime("jetson", null);  // no Jetson any more
  assert.deepEqual([element("jetsonHistoryRow").hidden, element("jetsonHistoryPanel").hidden], [true, true]);
});

test("an update that git could not describe is asked for again at the next opening", async () => {
  const gap = [{ ...updates[0], notes: null }];
  const { context, gets, press, settle } = page({ replies: [gap, updates, updates] });
  context.setUpdateHistoryTime("comma", now);
  await settle();
  for (const expected of [1, 1, 2, 2, 2]) {  // Opened, closed, opened: again. Then it is complete.
    await press("updateHistory");
    assert.equal(gets.length, expected);
  }
});

test("every language has the words", async () => {
  const used = [...read("js/pages/update_history.js").matchAll(/(?:text|updateHistoryText)\("([a-z_]+)"/g)].map((m) => `update_history_${m[1]}`);
  assert.ok(used.length > 10);
  for (const language of ["ko", "en", "zh"]) {
    const words = strings(language);
    for (const key of [...used, ...["restart", "stop", "park", "soon"].map((plan) => `jetson_update_auto_${plan}`)]) assert.ok(words[key], `${language} ${key}`);
  }
  const { context, element, press } = page({ language: "en", replies: [updates] });
  context.setUpdateHistoryTime("comma", now);
  await press("updateHistory");
  assert.match(element("updateHistoryPanel").words(), /Better screen\n소리를 없앴어요\n3 changes without a description/);
});
