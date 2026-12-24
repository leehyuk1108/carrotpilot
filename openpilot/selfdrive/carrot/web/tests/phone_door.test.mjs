import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

// A page just big enough for the row: elements with children, text, classes and a click.
class El {
  constructor(tag) { Object.assign(this, { tag, childNodes: [], dataset: {}, own: "", attributes: {}, className: "", isConnected: true, hidden: false }); }
  get classList() { return { toggle: () => {} }; }
  get textContent() { return this.own + this.childNodes.map((c) => c.textContent).join("|"); }
  set textContent(v) { this.own = String(v); this.childNodes = []; }
  append(...c) { this.childNodes.push(...c); }
  replaceChildren(...c) { this.childNodes = c; }
  setAttribute(k, v) { this.attributes[k] = v; }
  getClientRects() { return [1]; }
  all(className) { return [...(this.className.split(" ").includes(className) ? [this] : []), ...this.childNodes.flatMap((c) => c.all(className))]; }
}

const NONE = { ok: true, supported: true, started: true, stationary: true, board: true, parked: true, registered: false, state: "unregistered", name: null };
const PHONE = { address: "AA:BB:CC:00:11:22", name: "Fold" };

async function show(change = {}, answers = {}) {
  let first = null;
  const page = { status: { ...NONE, ...change }, posts: [] };
  globalThis.document = { createElement: (t) => new El(t), hidden: false };
  globalThis.requestAnimationFrame = (f) => { first = f; };
  const timer = globalThis.setTimeout;
  globalThis.setTimeout = () => 0;
  globalThis.fetch = async (url, options) => {
    if (page.down) throw new TypeError("offline");
    const operation = url.split("/api/phone-doors")[1].slice(1);
    if (operation) page.posts.push([operation, JSON.parse(options.body)]);
    const data = operation ? answers[operation] || { ok: true } : page.status;
    return { ok: data.ok, json: async () => data };
  };
  const { mountPhoneDoor } = await import("../src/features/settings/phone_door.js");
  const root = new El("div");
  mountPhoneDoor(root, "ko");
  page.settle = () => new Promise((r) => setImmediate(r));
  first?.();
  await page.settle();
  globalThis.setTimeout = timer;
  page.root = root;
  page.poll = async () => { globalThis.setTimeout = () => 0; first(); await page.settle(); globalThis.setTimeout = timer; };
  page.text = (c) => root.all(c).map((e) => e.textContent);
  page.press = async (label) => {
    const found = [...root.all("obd-device__pill"), ...root.all("obd-device__link")].filter((b) => b.textContent === label);
    assert.equal(found.length, 1, label);
    globalThis.setTimeout = () => 0;
    await found[0].onclick();
    await page.settle();
    globalThis.setTimeout = timer;
  };
  return page;
}

test("it is there only for a GM car with a registered board", async () => {
  for (const change of [{ board: false }, { supported: false }]) assert.equal((await show(change)).root.childNodes[0].hidden, true);
  assert.equal((await show()).root.childNodes[0].hidden, false);
  globalThis.__CARROT_BOOTSTRAP__ = { remoteAccess: true };
  assert.equal((await show()).root.childNodes.length, 0);
  delete globalThis.__CARROT_BOOTSTRAP__;
});

test("a phone is registered with the ignition on in P, after choosing and confirming it", async () => {
  const off = await show({ parked: false });
  assert.deepEqual(off.text("obd-device__pill"), []);
  assert.match(off.text("obd-device__note").join(), /시동을 켜고 P에/);

  const page = await show({}, { phones: { ok: true, phones: [PHONE] } });
  assert.deepEqual(page.text("obd-device__pill"), ["폰 등록"]);
  await page.press("폰 등록");
  assert.deepEqual(page.text("obd-device__name"), ["Fold"]);
  await page.press("선택");
  assert.match(page.text("obd-device__question")[0], /이 폰으로/);
  assert.equal(page.posts.length, 1);
  page.status = { ...NONE, registered: true, state: "near", name: "Fold" };
  await page.press("등록");
  assert.deepEqual(page.posts, [["phones", {}], ["register", { address: PHONE.address }]]);
  assert.match(page.text("obd-device__notice")[0], /등록했어요/);
  assert.deepEqual([page.text("obd-device__sub"), page.text("obd-device__link")], [["폰이 보임|Fold"], ["등록 해제"]]);
});

test("why it did not work is said, and nothing stays half chosen", async () => {
  const page = await show({}, { phones: { ok: true, phones: [PHONE] }, register: { ok: false, error: "app" } });
  await page.press("폰 등록");
  await page.press("선택");
  await page.press("등록");
  assert.match(page.text("obd-device__notice")[0], /My Traverse Next 앱을 열어/);
  assert.deepEqual(page.text("obd-device__pill"), ["폰 등록"]);
  const empty = await show({}, { phones: { ok: true, phones: [] } });
  await empty.press("폰 등록");
  assert.match(empty.text("obd-device__notice")[0], /짝지은 폰이 없어요/);
});

test("forgetting asks once, and can be left", async () => {
  const page = await show({ registered: true, state: "driving", name: "Fold" });
  await page.press("등록 해제");
  await page.press("취소");
  assert.equal(page.posts.length, 0);
  await page.press("등록 해제");
  page.status = { ...NONE };
  await page.press("등록 해제");
  assert.deepEqual(page.posts, [["forget", {}]]);
  assert.match(page.text("obd-device__notice")[0], /해제했어요/);
});

test("starting to drive takes the list away, and a comma that does not answer hides the row", async () => {
  const page = await show({}, { phones: { ok: true, phones: [PHONE] } });
  await page.press("폰 등록");
  page.status = { ...NONE, parked: false };
  await page.poll();
  assert.deepEqual(page.text("obd-device__pill"), []);
  page.down = true;
  await page.poll();
  assert.equal(page.root.childNodes[0].hidden, true);
});

test("every state and server error has its words in all three languages", () => {
  const source = readFileSync(new URL("../src/features/settings/phone_door.js", import.meta.url), "utf8");
  const text = new Function(source.slice(source.indexOf("const text ="), source.indexOf("async function request")) + "return text;")();
  const server = readFileSync(new URL("../../server/features/phone_doors.py", import.meta.url), "utf8");
  const errors = [...server.matchAll(/Rejected\((?:"(\w+)" if [^"]* else )?"(\w+)"\)/g)].flatMap((m) => [m[1], m[2]].filter(Boolean));
  assert.ok(errors.length >= 10 && errors.includes("insecure") && errors.includes("unreachable"));
  for (const language of ["en", "zh"]) assert.deepEqual(Object.keys(text[language]), Object.keys(text.ko));
  for (const key of [...errors, "storage", "near", "away", "driving", "starting", "unregistered"]) assert.ok(text.ko[key], key);
});
