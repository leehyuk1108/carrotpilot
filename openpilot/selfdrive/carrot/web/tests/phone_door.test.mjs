import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import { createPhoneDoor } from "../src/features/tools/phone_door.js";

const read = (path) => readFileSync(new URL(path, import.meta.url), "utf8");
const FOLD = { address: "AA:BB:CC:00:11:22", name: "Fold", paired: true, bonded: true, phone: true };
const OLD = { ...FOLD, address: "AA:BB:CC:00:11:33", name: "Old" };
const NONE = { ok: true, supported: true, started: true, stationary: true, doors: "board", parked: true, address: null, state: "unregistered" };

function element(tag, text, className) {
  return { tag, className, own: text ?? "", children: [], dataset: {}, attributes: {}, append(...c) { this.children.push(...c); },
    setAttribute(k, v) { this.attributes[k] = v; }, get text() { return [this.own, ...this.children.map((c) => c.text)].filter(Boolean).join("|"); } };
}

async function sheet(change = {}, answers = {}) {
  const page = { status: { ...NONE, ...change }, posts: [], drawn: [] };
  globalThis.fetch = async (url, options) => {
    if (page.down) throw new TypeError("offline");
    const operation = url.split("/api/phone-doors")[1].slice(1), data = operation ? answers[operation] || { ok: true } : page.status;
    if (operation) {
      page.posts.push([operation, JSON.parse(options.body).address]);
      if (data.ok) page.status = { ...page.status, address: operation === "register" ? JSON.parse(options.body).address : null, state: "starting" };
    }
    return { ok: data.ok, json: async () => data };
  };
  const door = createPhoneDoor({ language: "ko", element, run: async (action) => { await action(); await door.refresh(); },
    render: () => page.drawn.push(door.row(FOLD).text) });
  Object.assign(page, { door, row: (d = FOLD) => door.row(d), tap: (d = FOLD) => door.row(d).onclick() });
  await door.refresh();
  return page;
}
const on = (page, device) => page.row(device).attributes["aria-checked"] === "true";

test("the switch is there for paired phones only, on a car whose doors the comma can work", async () => {
  const page = await sheet();
  assert.equal(on(page), false);
  for (const change of [{ paired: false }, { bonded: false }, { phone: false }]) assert.equal(page.row({ ...FOLD, ...change }), null);
  for (const change of [{ doors: null }, { supported: false }]) assert.equal((await sheet(change)).row(), null);
  const down = await sheet();
  down.down = true;
  await down.door.refresh();
  assert.ok(down.row(), "a read that failed does not make it blink");
  const never = createPhoneDoor({ language: "ko", element });
  await never.refresh();
  assert.equal(never.row(FOLD), null);
});

test("one tap makes a phone the one that opens the car, and another phone takes over", async () => {
  const page = await sheet();
  await page.tap();
  assert.deepEqual(page.posts, [["register", FOLD.address]]);
  assert.match(page.drawn[0], /확인하고 있어요/);
  assert.deepEqual([on(page), on(page, OLD)], [true, false]);
  await page.tap(OLD);
  assert.deepEqual([on(page), on(page, OLD)], [false, true]);
  page.status = { ...page.status, state: "near" };
  await page.door.refresh();
  assert.match(page.row(OLD).text, /폰이 보임/);
  assert.doesNotMatch(page.row().text, /폰이/);
});

test("out of P a phone cannot be switched on, and the row says what it takes", async () => {
  const page = await sheet({ parked: false });
  assert.match(page.row().text, /걸어오면.*시동을 켜고 P에/);
  await page.tap();
  assert.equal(page.posts.length, 0);
  assert.match(page.row().children[0].children[1].className, /is-warn/);
  page.status = { ...page.status, parked: true };
  await page.door.refresh();
  assert.doesNotMatch(page.row().text, /시동/);
});

test("switching off where it cannot be switched on again takes a second tap", async () => {
  const page = await sheet({ parked: false, address: FOLD.address, state: "near" });
  await page.tap();
  assert.equal(page.posts.length, 0);
  assert.match(page.row().text, /한 번 더/);
  const now = Date.now;
  Date.now = () => now() + 9000;
  assert.doesNotMatch(page.row().text, /한 번 더/);
  await page.tap();
  assert.equal(page.posts.length, 0, "the first tap is forgotten after a while");
  Date.now = now;
  await page.tap();
  assert.deepEqual(page.posts, [["forget", FOLD.address]]);
  assert.equal(on(page), false);
  const parked = await sheet({ address: FOLD.address, state: "near" });
  await parked.tap();
  assert.equal(parked.posts.length, 1);
});

test("why it did not work is said under the phone it was tried with", async () => {
  const page = await sheet({ address: OLD.address, state: "near" }, { register: { ok: false, error: "app" } });
  await page.tap();
  assert.match(page.row().text, /HLINK 앱을/);
  assert.doesNotMatch(page.row(OLD).text, /HLINK/);
  assert.deepEqual([on(page), on(page, OLD)], [false, true]);
});

test("every server error has its words in both languages", () => {
  const source = read("../src/features/tools/phone_door.js");
  const words = new Function(source.slice(source.indexOf("const WORDS ="), source.indexOf("const SURE_MS")) + "return WORDS;")();
  const errors = [...read("../../server/features/phone_doors.py").matchAll(/Rejected\((?:"(\w+)" if [^"]* else )?"(\w+)"\)/g)].flatMap((m) => [m[1], m[2]].filter(Boolean));
  assert.ok(errors.length >= 9 && errors.includes("insecure") && errors.includes("unreachable"));
  assert.deepEqual(Object.keys(words.en), Object.keys(words.ko));
  for (const key of [...errors, "storage", "near", "away"]) assert.ok(words.ko[key], key);
});

test("the sheet draws the switch under its phone, and again whenever it changes", () => {
  const source = read("../src/features/tools/bluetooth.js");
  assert.match(source, /phones\.flatMap\(d => \[deviceRow\(d\), door\.row\(d\)\]/);
  assert.match(source, /door: door\.signature\(\)/);
  assert.doesNotMatch(read("../src/features/settings/connected_devices.js"), /phone_door/i);
});

test("without the board it says that the doors go through the phone's Multipack, and what is missing for that", async () => {
  assert.doesNotMatch((await sheet()).row().text, /멀티팩/);
  const page = await sheet({ doors: "phone" }, { register: { ok: false, error: "multipack" } });
  assert.match(page.row().text, /이 폰의 멀티팩으로/);
  await page.tap();
  assert.match(page.row().text, /앱 설정에서 멀티팩에 로그인/);
  assert.equal(on(page), false);
  for (const [error, text] of [["key", /키가 이 콤마의 키와 달라요/], ["oldApp", /최신으로 업데이트/]]) {
    const other = await sheet({ doors: "phone" }, { register: { ok: false, error } });
    await other.tap();
    assert.match(other.row().text, text);
  }
});
