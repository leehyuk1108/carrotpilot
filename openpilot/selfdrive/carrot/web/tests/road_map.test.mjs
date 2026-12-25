import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";

const source = await readFile(new URL("../js/pages/road_map.js", import.meta.url), "utf8");
const html = await readFile(new URL("../navigation.html", import.meta.url), "utf8");
const settle = () => new Promise((resolve) => setImmediate(resolve));
const base = { state: "missing", reason: null, installed: null, deletes_drives: false, done: 0, size: 81551863, version: "2026-12-22", file: null, job: 0, line: null, network: "wifi" };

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
    AbortController, document, navigator: { language }, localStorage: { getItem: () => language },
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
const writes = (p) => p.requests.filter(({ method }) => method).map(({ method, body }) => [method, body && JSON.parse(body).line]);
const agreed = (p) => p.requests.filter(({ body }) => body).map(({ body }) => JSON.parse(body));

test("on Wi-Fi one press starts the download and the card follows it", async () => {
  const p = await page();
  assert.equal(p.element("roadMap").hidden, false);
  assert.deepEqual(p.labels(), ["지도 받기 (82 MB)"]);
  p.set({ state: "waiting" });
  await p.press("지도 받기");
  assert.deepEqual(writes(p), [["POST", "free"]]);
  assert.match(p.element("roadMapDetail").textContent, /곧 시작/);
  p.set({ state: "downloading", done: 40775932 });
  await p.tick();
  assert.equal(p.element("roadMapState").textContent, "받는 중 50%");
  assert.equal(p.element("roadMapProgress").hidden, false);
  assert.equal(p.timers()[0].delay, 1000);
  p.set({ state: "ready", installed: "ready" });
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
    assert.match(p.element("roadMapDetail").textContent, /82 MB.*'Wi-Fi에서만 받기'는 휴대폰 핫스팟/);
    await p.press("닫기");
    assert.deepEqual(writes(p), []);
    await p.press("지도 받기");
    await p.press("Wi-Fi에서만");
    assert.deepEqual(writes(p), [["POST", "wifi"]]);
  }
  const p = await page({ network: "mobile", state: "waiting", reason: "wifi" });
  await p.press("모바일 데이터로 받기");
  assert.deepEqual(writes(p), []);
  await p.press("모바일 데이터로 받기");
  assert.deepEqual(writes(p), [["POST", "mobile"]]);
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
  assert.deepEqual((await page({ installed: "older" })).labels(), ["새 지도 받기 (82 MB)"]);
});

test("a map somebody put there, one nobody can read and one not looked at yet", async () => {
  const other = await page({ installed: "other" });
  assert.match(other.element("roadMapState").textContent, /직접 넣은 지도/);
  assert.deepEqual(other.labels(), ["이 지도로 바꾸기 (82 MB)"]);
  assert.deepEqual(writes(other), []);
  const broken = await page({ installed: "broken" });
  assert.match(broken.element("roadMapDetail").textContent, /읽을 수 없습니다/);
  assert.deepEqual(broken.labels(), ["지도 받기 (82 MB)"]);
  const checking = await page({ state: "checking", installed: "unchecked" });
  assert.deepEqual([checking.element("roadMapState").textContent, ...checking.labels()], ["확인 중"]);
  assert.equal(checking.timers()[0].delay, 1000);
});

test("the oldest drives go only after the owner was told", async () => {
  const p = await page({ deletes_drives: true });
  await p.press("지도 받기");
  assert.deepEqual(writes(p), []);
  assert.match(p.element("roadMapDetail").textContent, /주행 기록이 약 82 MB만큼 먼저 지워질 수/);
  assert.deepEqual(p.labels(), ["받기", "닫기"]);
  await p.press("닫기");
  assert.deepEqual(writes(p), []);
  await p.press("지도 받기");
  await p.press("받기");
  assert.deepEqual(agreed(p), [{ line: "free", drives: true, version: "2026-12-22", installed: null, file: null, job: 0 }]);
  const later = await page({ deletes_drives: true, state: "waiting", reason: "drives", line: "mobile", network: "mobile" });
  assert.match(later.element("roadMapDetail").textContent, /주행 기록이 지워질 수 있어서 멈췄습니다/);
  assert.deepEqual(later.labels(), ["계속 받기", "취소"]);
  await later.press("계속 받기");
  assert.deepEqual(writes(later), []);
  await later.press("모바일 데이터로 받기");
  assert.deepEqual(agreed(later).map(({ drives, line }) => [drives, line]), [[true, "mobile"]]);
  const q = await page({ deletes_drives: true, network: "mobile" });
  await q.press("지도 받기");
  assert.match(q.element("roadMapDetail").textContent, /모바일 데이터.*주행 기록/);
  assert.match((await page({ deletes_drives: true, state: "waiting", reason: "wifi" })).element("roadMapDetail").textContent, /Wi-Fi.*주행 기록/);
});

test("a Wi-Fi that may be a phone's hotspot is one the owner says yes to", async () => {
  const p = await page({ network: "guessed" });
  await p.press("지도 받기");
  assert.deepEqual(writes(p), []);
  assert.match(p.element("roadMapDetail").textContent, /82 MB.*핫스팟/);
  await p.press("받기");
  assert.deepEqual(agreed(p), [{ line: "wifi", drives: false, version: "2026-12-22", installed: null, file: null, job: 0 }]);
});

test("a hotspot after a press on a free Wi-Fi, and a part that would be sent twice, are asked about", async () => {
  for (const [reason, network, label, line] of [["hotspot", "guessed", "이 Wi-Fi로 받기", "wifi"], ["again", "guessed", "이 Wi-Fi로 받기", "wifi"], ["again", "metered", "모바일 데이터로 받기", "mobile"]]) {
    const p = await page({ state: "waiting", reason, network, line: "free" });
    assert.match(p.element("roadMapDetail").textContent, reason === "hotspot" ? /핫스팟일 수도/ : /처음부터/);
    assert.deepEqual(p.labels(), [label, "취소"]);
    await p.press(label);
    assert.deepEqual(writes(p), []);
    await p.press(line === "wifi" ? "받기" : label);
    assert.deepEqual(writes(p), [["POST", line]]);
  }
  for (const [reason, network] of [["again", "none"], ["again", "wifi"], ["wifi", "wifi"]]) assert.deepEqual((await page({ state: "waiting", reason, network })).labels(), ["취소"]);
});

test("a question is taken back when what it is about changes", async () => {
  const changes = [{ installed: "unchecked", file: "1-2-3" }, { network: "guessed" }, { deletes_drives: true }, { network: "wifi" }];
  for (const change of changes) {
    const p = await page({ network: "mobile" });
    await p.press("지도 받기");
    p.set({ done: 5 });
    await p.tick();
    assert.equal(p.element("roadMapState").textContent, "받을까요?");
    p.set(change);
    await p.tick();
    assert.notEqual(p.element("roadMapState").textContent, "받을까요?");
    assert.match(p.element("roadMapDetail").textContent, /상태가 바뀌었습니다/);
    assert.deepEqual(writes(p), []);
    await p.press("지도 받기");  // and the next press says it as it is now
    assert.deepEqual(writes(p).length, change.network === "wifi" ? 1 : 0);
  }
  const same = await page({ installed: "other", file: "1-2-3", network: "guessed" });
  await same.press("이 지도로 바꾸기");
  same.set({ file: "4-5-6" });
  await same.tick();
  assert.match(same.element("roadMapDetail").textContent, /상태가 바뀌었습니다/);
  await same.press("이 지도로 바꾸기");
  await same.press("받기");
  assert.deepEqual(agreed(same).map(({ file }) => file), ["4-5-6"]);
});

test("a question about a download that goes on or is there is closed without a word", async () => {
  for (const change of [{ state: "ready", installed: "ready", file: "1-2-3", network: null, deletes_drives: false }, { state: "downloading", reason: null, deletes_drives: false }]) {
    const p = await page({ state: "waiting", reason: "drives", deletes_drives: true, line: "wifi" });
    await p.press("계속 받기");
    p.set(change);
    await p.tick();
    assert.doesNotMatch(p.element("roadMapDetail").textContent, /다시 눌러/);
    assert.deepEqual(p.labels(), change.state === "ready" ? [] : ["취소"]);
  }
});

test("a press says which state of things it answers", async () => {
  const p = await page({ job: "a-1" });
  await p.press("지도 받기");
  assert.deepEqual(agreed(p).map(({ job }) => job), ["a-1"]);
  const other = await page({ network: "mobile", job: "a-1" });
  await other.press("지도 받기");
  other.set({ job: "a-2" });  // somebody pressed elsewhere, or the comma started again
  await other.tick();
  assert.match(other.element("roadMapDetail").textContent, /상태가 바뀌었습니다/);
  assert.deepEqual(writes(other), []);
});

test("no answer at all gives the buttons back, and the next look tells what became of the press", async () => {
  const p = await page({ state: "waiting", reason: "wifi", network: "mobile", line: "free" }, { fetcher: ({ method, signal }) => method &&
    new Promise((_, reject) => signal.addEventListener("abort", () => reject(new Error("aborted")))) });
  await p.press("모바일 데이터로 받기");
  p.press("모바일 데이터로 받기");
  await settle();
  assert.ok(p.element("roadMapActions").children.every((b) => b.disabled));
  p.timers().find(({ delay }) => delay === 20000).fn();
  await settle();
  assert.match(p.element("roadMapDetail").textContent, /다시 눌러/);
  assert.ok(p.element("roadMapActions").children.every((b) => !b.disabled));
  p.set({ reason: "server", line: "mobile", job: 1 });  // it had arrived
  p.timers().find(({ delay }) => delay === 1000).fn();
  await settle();
  assert.match(p.element("roadMapDetail").textContent, /서버에 연결하지/);
});

test("another map since the request, or since the page was looked at", async () => {
  const p = await page({ state: "waiting", reason: "changed", installed: "other" });
  assert.match(p.element("roadMapDetail").textContent, /지도 파일이 바뀌어서/);
  assert.deepEqual(p.labels(), ["이 지도로 바꾸기", "취소"]);
  await p.press("이 지도로 바꾸기");
  await p.press("받기");
  assert.deepEqual(agreed(p).map(({ installed }) => installed), ["other"]);
  const stale = await page({}, { fetcher: ({ method }) => method && { ok: false, status: 409, json: async () => ({ ...base, installed: "other" }) } });
  stale.set({ installed: "other" });
  await stale.press("지도 받기");
  assert.deepEqual(agreed(stale).map(({ installed }) => installed), [null]);
  assert.match(stale.element("roadMapDetail").textContent, /상태가 바뀌었습니다/);
  assert.deepEqual(stale.labels(), ["이 지도로 바꾸기 (82 MB)"]);
  await stale.tick();
  assert.match(stale.element("roadMapDetail").textContent, /상태가 바뀌었습니다/);
});

test("a press whose answer was lost, and the map is there", async () => {
  const p = await page({}, { fetcher: ({ method }) => method && Promise.reject(new TypeError("Failed to fetch")) });
  await p.press("지도 받기");
  assert.match(p.element("roadMapDetail").textContent, /다시 눌러/);
  p.set({ state: "ready", installed: "ready" });
  await p.tick();
  assert.equal(p.element("roadMapState").textContent, "준비됨");
  assert.doesNotMatch(p.element("roadMapDetail").textContent, /다시 눌러/);
});

test("starting over on mobile data takes a second yes", async () => {
  const p = await page({ network: "mobile", state: "waiting", reason: "again" });
  assert.match(p.element("roadMapDetail").textContent, /처음부터/);
  await p.press("모바일 데이터로 받기");
  assert.deepEqual(writes(p), []);
  await p.press("모바일 데이터로 받기");
  assert.deepEqual(writes(p), [["POST", "mobile"]]);
});

test("a refused press says from where it works, a broken line does not speak English", async () => {
  const refused = await page({}, { fetcher: ({ method }) => method && { ok: false, status: 403, json: async () => { throw new Error("no JSON"); } } });
  await refused.press("지도 받기");
  assert.match(refused.element("roadMapDetail").textContent, /IP 주소/);
  const broken = await page({}, { fetcher: ({ method }) => method && Promise.reject(new TypeError("Failed to fetch")) });
  await broken.press("지도 받기");
  assert.match(broken.element("roadMapDetail").textContent, /^요청을 보내지 못했습니다/);
});

test("everything it says has its words, in three languages", async () => {
  const reasons = ["offline", "wifi", "again", "hotspot", "space", "server", "drives", "changed", null];
  const states = [...reasons.map((reason) => ({ state: "waiting", reason })), ...[null, "older", "other", "broken", "unchecked"].map((installed) => ({ installed })),
    { state: "checking" }, { state: "downloading", done: 5e6 }, { state: "ready" }, { reason: "damaged" }];
  const all = states.flatMap((state) => ["wifi", "guessed", "mobile", "none"].flatMap((network) => [false, true].map((deletes_drives) => ({ ...state, network, deletes_drives }))));
  for (const [language, own] of [["ko", /[가-힣]/], ["en-US", /[a-z]{3}/], ["zh-CN", /[\u4e00-\u9fff]/]]) {
    const said = async (p) => {
      const parts = [p.element("roadMapTitle"), p.element("roadMapState"), p.element("roadMapDetail")].map((e) => e.textContent).concat(p.labels());
      for (const words of parts) {
        assert.ok(own.test(words) && !/undefined|null|NaN/.test(words), `${language}: ${words}`);
        if (language !== "ko") assert.doesNotMatch(words, /[가-힣]/);
        if (language !== "zh-CN") assert.doesNotMatch(words, /[\u4e00-\u9fff]/);
      }
      return parts[2];
    };
    const waits = new Set();
    for (const state of all) {
      const p = await page(state, { language });
      const words = await said(p);
      if (state.state === "waiting" && !state.deletes_drives) waits.add(words);
      const [ask] = p.element("roadMapActions").children;
      if (!ask || ["downloading", "waiting"].includes(state.state)) continue;
      await ask.events.click();
      await said(p);
    }
    assert.equal(waits.size, reasons.length, language);
    assert.equal((await page({}, { language })).element("roadMap").lang, language.slice(0, 2));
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
