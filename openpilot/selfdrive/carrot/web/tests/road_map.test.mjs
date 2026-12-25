import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";

const source = await readFile(new URL("../js/pages/road_map.js", import.meta.url), "utf8");
const html = await readFile(new URL("../navigation.html", import.meta.url), "utf8");
const settle = () => new Promise((resolve) => setImmediate(resolve));
const base = { state: "missing", reason: null, installed: false, done: 0, size: 81551863, version: "2026-12-22", mobile: false, network: "wifi" };

class Element {
  constructor() { this.textContent = ""; this.hidden = false; this.children = []; this.events = {}; this.style = {}; }
  set innerHTML(_) { throw new Error("Unsafe HTML rendering"); }
  addEventListener(name, callback) { this.events[name] = callback; }
  replaceChildren(...children) { this.children = children; }
}

async function page(state = {}, { language = "ko", fetcher } = {}) {
  let saved = { ...base, ...state };
  const elements = new Map([...html.matchAll(/id="(roadMap[^"]*)"/g)].map((match) => [match[1], new Element()]));
  elements.get("roadMap").hidden = true;
  const document = new Element(), requests = [], timers = [];
  document.hidden = false;
  document.getElementById = (id) => elements.get(id);
  document.createElement = () => new Element();
  vm.runInNewContext(source, {
    document, navigator: { language }, localStorage: { getItem: () => language },
    setTimeout: (fn, delay) => { timers.push({ fn, delay }); return timers.length; }, clearTimeout: (id) => { if (id) timers[id - 1] = null; },
    fetch: async (url, options) => {
      assert.equal(url, "/api/navigation/road-map");
      requests.push(options);
      const override = fetcher?.(options, requests.length);
      if (override) return override;
      return { ok: true, json: async () => ({ ...saved }) };
    },
  });
  await settle();
  const element = (id) => elements.get(id);
  const buttons = () => element("roadMapActions").children;
  return {
    element, document, requests, set: (value) => { saved = { ...saved, ...value }; },
    labels: () => buttons().map((b) => b.textContent),
    press: async (label) => { await buttons().find((b) => b.textContent.startsWith(label)).events.click(); await settle(); },
    timers: () => timers.filter(Boolean),
    tick: async () => { const [next] = timers.filter(Boolean); timers.fill(null); next.fn(); await settle(); },
  };
}
const writes = (p) => p.requests.filter(({ method }) => method).map(({ method, body }) => [method, body && JSON.parse(body).mobile]);

test("on Wi-Fi one press starts the download and the card follows it", async () => {
  const p = await page();
  assert.equal(p.element("roadMap").hidden, false);
  assert.deepEqual(p.labels(), ["지도 받기 (82 MB)"]);
  p.set({ state: "waiting" });
  await p.press("지도 받기");
  assert.deepEqual(writes(p), [["POST", false]]);
  assert.match(p.element("roadMapDetail").textContent, /곧 시작/);
  p.set({ state: "downloading", done: 40775932 });
  await p.tick();
  assert.equal(p.element("roadMapState").textContent, "받는 중 50%");
  assert.equal(p.element("roadMapProgress").hidden, false);
  assert.equal(p.timers()[0].delay, 1000);
  p.set({ state: "ready", installed: true });
  await p.tick();
  assert.equal(p.element("roadMapState").textContent, "준비됨");
  assert.deepEqual(p.labels(), []);
  assert.equal(p.element("roadMapProgress").hidden, true);
  assert.equal(p.timers().length, 0, "nothing left to ask for");
});

test("mobile data is used only after the owner was told how much it takes", async () => {
  for (const network of ["mobile", "metered", "none"]) {
    const p = await page({ network });
    await p.press("지도 받기");
    assert.deepEqual(writes(p), []);
    assert.match(p.element("roadMapDetail").textContent, /82 MB/);
    await p.press("닫기");
    assert.deepEqual(writes(p), []);
    await p.press("지도 받기");
    await p.press("Wi-Fi에서만");
    assert.deepEqual(writes(p), [["POST", false]]);
  }
  const p = await page({ network: "mobile", state: "waiting", reason: "wifi" });
  await p.press("모바일 데이터로 받기");
  assert.deepEqual(writes(p), []);
  await p.press("모바일 데이터로 받기");
  assert.deepEqual(writes(p), [["POST", true]]);
});

test("cancel, a failed press, a damaged file and a new map", async () => {
  const p = await page({ state: "downloading", done: 1 }, { fetcher: ({ method }, n) => method && n < 3 ? { ok: false, json: async () => ({ error: "x" }) } : null });
  await p.press("취소");
  assert.match(p.element("roadMapDetail").textContent, /다시 눌러/);
  p.set({ state: "missing" });
  await p.press("취소");
  assert.deepEqual(writes(p).map(([method]) => method), ["DELETE", "DELETE"]);
  assert.deepEqual(p.labels(), ["지도 받기 (82 MB)"]);
  assert.match((await page({ reason: "damaged" })).element("roadMapDetail").textContent, /온전하지 않아/);
  assert.deepEqual((await page({ installed: true })).labels(), ["새 지도 받기 (82 MB)"]);
});

test("every wait has its words, in both languages", async () => {
  for (const language of ["ko", "en"]) {
    const seen = new Set();
    for (const reason of ["offline", "wifi", "space", "server", null]) {
      const p = await page({ state: "waiting", reason }, { language });
      const words = p.element("roadMapDetail").textContent;
      assert.ok(words && !/undefined|null/.test(words));
      assert.equal(/[가-힣]/.test(words + p.element("roadMapState").textContent + p.labels().join("")), language === "ko");
      seen.add(words);
    }
    assert.equal(seen.size, 5);
  }
});

test("no card without an answer, and no polling behind another tab", async () => {
  const p = await page({}, { fetcher: () => ({ ok: false, json: async () => ({ error: "Not found" }) }) });
  assert.equal(p.element("roadMap").hidden, true);
  const q = await page();
  q.document.hidden = true;
  q.document.events.visibilitychange();
  assert.equal(q.timers().length, 0);
  q.document.hidden = false;
  q.document.events.visibilitychange();
  await settle();
  assert.equal(q.requests.length, 2);
});

test("the map page loads it and names the source of the data", () => {
  assert.match(html, /src="\/js\/pages\/road_map.js" defer/);
  assert.match(html, /OpenStreetMap contributors<\/a> \(ODbL\)/);
});
