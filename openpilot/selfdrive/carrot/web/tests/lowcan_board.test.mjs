import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

// A page just big enough for the board rows: elements with children, text, classes and a click.
class El {
  constructor(tag) { Object.assign(this, { tag, childNodes: [], dataset: {}, own: "", attributes: {}, className: "", isConnected: true }); }
  get classList() { return { toggle: () => {}, contains: () => false }; }
  get textContent() { return this.own + this.childNodes.map((c) => c.textContent).join("|"); }
  set textContent(v) { this.own = String(v); this.childNodes = []; }
  append(...c) { this.childNodes.push(...c); }
  replaceChildren(...c) { this.childNodes = c; }
  setAttribute(k, v) { this.attributes[k] = v; }
  getClientRects() { return [1]; }
  all(className) { return [...(this.className.split(" ").includes(className) ? [this] : []), ...this.childNodes.flatMap((c) => c.all(className))]; }
}

const BOARD = { ok: true, supported: true, started: false, stationary: true, registered: true, state: "connected",
  firmware: "tx22-20261224", address: "02:00:00:00:00:01", latest: null, update: null };
const NEW = "tx23-20261224";

async function show(change, posts = [], answer = { ok: true }) {
  let first = null;
  globalThis.document = { createElement: (t) => new El(t), hidden: false };
  globalThis.requestAnimationFrame = (f) => { first = f; };
  const timer = globalThis.setTimeout;
  globalThis.setTimeout = () => 0;
  globalThis.fetch = async (url, options) => {
    if (options.method === "POST") posts.push(url);
    const data = options.method === "POST" ? answer : { ...BOARD, ...change };
    return { status: data.ok ? 200 : 409, ok: data.ok, json: async () => data };
  };
  const { mountLowCanBoard } = await import("../src/features/settings/lowcan_board.js");
  const root = new El("div");
  mountLowCanBoard(root, "ko");
  first();
  await new Promise((r) => setImmediate(r));
  globalThis.setTimeout = timer;
  const text = (c) => root.all(c).map((e) => e.textContent);
  return { root, text, notes: text("obd-device__note"), pills: text("obd-device__pill"), links: text("obd-device__link") };
}

test("a board on the comma's own firmware says so and offers nothing", async () => {
  const v = await show({ firmware: NEW });
  assert.deepEqual(v.text("obd-device__sub"), [`연결됨|${NEW}|최신|${BOARD.address}`]);
  assert.deepEqual([v.pills, v.links], [[], ["등록 해제"]]);
  assert.match(v.notes[0], /^콤마 알림이/);
});

test("newer firmware: it says it will install by itself, and one button does it now", async () => {
  const posts = [], v = await show({ latest: NEW }, posts);
  assert.deepEqual(v.pills, ["업데이트"]);
  assert.match(v.notes[0], new RegExp(`새 펌웨어가 있어요\\(${NEW}\\).*저절로`));
  assert.ok(!v.text("obd-device__sub")[0].includes("최신"));
  await v.root.all("obd-device__pill")[0].onclick();
  assert.deepEqual(posts, ["/api/lowcan/board/update"]);
  assert.deepEqual((await show({ latest: NEW, started: true })).pills, []);              // ignition on: only the note
  assert.deepEqual((await show({ latest: NEW, state: "old_firmware", firmware: "tx9-20261222" })).pills, ["업데이트"]);
});

test("while it runs the progress is shown and nothing can be pressed; a failure keeps the button", async () => {
  let v = await show({ latest: NEW, update: { state: "sending", percent: 45 } });
  assert.deepEqual([v.notes, v.pills, v.links], [["보드를 업데이트하고 있어요 · 45%"], [], []]);
  v = await show({ state: "searching", firmware: null, update: { state: "restarting", percent: null } });
  assert.deepEqual([v.notes, v.pills, v.links], [["보드가 새 펌웨어로 켜지고 있어요…"], [], []]);
  v = await show({ latest: NEW, update: { state: "failed", percent: null } });
  assert.match(v.notes[0], /그대로 동작해요/);
  assert.deepEqual(v.pills, ["업데이트"]);
});

test("every server error and update state has its words in all three languages", () => {
  const source = readFileSync(new URL("../src/features/settings/lowcan_board.js", import.meta.url), "utf8");
  const text = new Function(source.slice(source.indexOf("const text ="), source.indexOf("const NOTES")) + "return text;")();
  const keys = Object.keys(text.ko);
  for (const language of ["en", "zh"]) {
    assert.deepEqual(Object.keys(text[language]), keys);
    for (const [key, hole] of [["updateReady", "{version}"], ["sending", "{percent}"]]) assert.ok(text[language][key].includes(hole) && text.ko[key].includes(hole));
  }
  for (const key of ["latest", "driving", "busy", "offlineBoard", "sending", "restarting", "failed", "updating"]) assert.ok(keys.includes(key), key);
});
