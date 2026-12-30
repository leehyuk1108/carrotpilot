import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");

const strings = (() => {
  let found;
  vm.runInNewContext(read("js/translations/ko.js"), { window: { CarrotTranslations: { register(_l, t) { found = t.strings; } } } });
  return found;
})();

const models = [{ sha: "a", name: "N16 Nav", size: 810e6, nav: true }, { sha: "b", name: "Springbok", size: 766e6, nav: false },
  { sha: "c", name: "LS2 Nav L10B", size: 793e6, nav: true, unavailable: true }];
const link = { state: "ready", fresh: true, style: "good", transport: "usb", protocol: 3, device: "Orin NX", runtime: "10.3.0",
  health: { fresh: true, severity: "ok", temp_c: 58.3, addresses: ["192.0.2.2"] } };
const selection = { models, compatible: true, approved: "a", ready: "a", loaded: "a", cached: ["a"] };
const answer = (s = {}, l = {}, rest = {}) => ({ supported: true, paired: true, v3_paired: true, csrf: "test", usb_internet: true,
  settings: { usb_management: false }, ...rest, selection: { ...selection, ...s }, jetlink: { ...link, ...l } });
const status = { jetson_connected: true, jetlink: { label: "jetSON", fresh: true, state: "ready", severity: "ok", temp_c: 58.3 } };

function panel() {
  const elements = new Map();
  const make = () => ({ textContent: "", value: "", checked: false, disabled: false, hidden: false, dataset: {}, style: {}, rows: [],
    classList: { toggle() {} }, attributes: {}, setAttribute(name, value) { this.attributes[name] = value; },
    append(...rows) { this.rows.push(...rows); }, replaceChildren(...rows) { this.rows = rows; }, blur() {} });
  const el = (id) => { if (!elements.has(id)) elements.set(id, make()); return elements.get(id); };
  const sent = [], toasts = [];
  const context = vm.createContext({
    document: { hidden: false, activeElement: null, addEventListener() {}, getElementById: el, createElement: make },
    window: { addEventListener() {} }, CURRENT_PAGE: "tools", clearTimeout() {}, setTimeout() {},
    Option: function (label, value) { return { ...make(), textContent: label, value }; },
    getUIText: (key, fallback, vars) => {
      assert.ok(strings[key] || fallback, `no Korean text for ${key}`);
      return (strings[key] || fallback).replace(/\{(\w+)\}/g, (_m, name) => vars?.[name] ?? "");
    },
    showAppToast: (words) => toasts.push(words), appConfirm: async () => true,
    getJson: () => new Promise(() => {}),
    requestJson: async (url, options) => { sent.push({ url, csrf: options.headers["X-HL-CSRF"], ...JSON.parse(options.body) }); return { selection, operation: { state: "running" } }; },
  });
  vm.runInContext(read("js/pages/jetson.js"), context);
  const card = () => ({ name: el("jetsonModelName").textContent, state: el("jetsonModelState").textContent, detail: el("jetsonModelDetail").textContent,
    amount: el("jetsonModelAmount").textContent, tone: el("jetsonModelCard").dataset.state,
    apply: el("btnJetsonModelApply").hidden ? "" : el("btnJetsonModelApply").textContent, cancel: el("btnJetsonModelCancel").hidden ? "" : el("btnJetsonModelCancel").textContent });
  const options = () => el("jetsonModelSelect").rows.flatMap((row) => row.rows.length ? row.rows : [row]);
  const facts = () => Object.fromEntries(el("jetsonLinkFacts").rows.map((row) => row.rows.map((cell) => cell.textContent)));
  const pick = (sha) => { el("jetsonModelSelect").value = sha; el("jetsonModelSelect").onchange(); };
  const ahead = () => el("jetsonModelsAhead").hidden ? [] : el("jetsonModelsAhead").rows.map((row) => [...row.rows[0].rows.map((cell) => cell.textContent), row.className, ...row.rows.slice(1).map((b) => b.textContent)]);
  return { context, el, card, options, facts, pick, ahead, sent, toasts };
}

test("the card says in one line what the Jetson does", () => {
  const { context, el, card } = panel();
  const show = (s, l) => { context.updateJetsonPanel(answer(s, l)); return card(); };
  assert.deepEqual(show({ active: "a", gpu_ms: 31.42 }), { name: "N16 Nav", state: "사용 중 · GPU 31.4 ms", detail: "", amount: "내비 경로 입력 지원 · 810 MB", tone: "compiled", apply: "", cancel: "" });
  assert.equal(show().state, "준비 완료");
  assert.deepEqual([show({ approved: "", ready: "" }).name, card().state], ["모델을 고르세요", "연결됨"]);
  assert.match(card().detail, /N16 Nav/);
  assert.equal(el("jetsonModelChangeLabel").textContent, "고르기");

  const loading = show({ pending: "b", ready: "", stage: "download", fraction: 0.42 });
  assert.deepEqual([loading.name, loading.state, loading.tone, loading.cancel], ["Springbok", "내려받는 중 42%", "running", "바꾸기 취소"]);
  assert.equal(el("jetsonModelProgressBar").style.width, "42%");
  assert.deepEqual([show({ pending: "b" }).state, el("jetsonModelProgress").hidden], ["정차하면 준비", true]);
  // One that it has does not wait for park, only for the end of an engagement.
  assert.deepEqual([show({ pending: "b", cached: ["a", "b"] }).state, card().cancel], ["인게이지가 풀리면 전환", "바꾸기 취소"]);
  assert.match(card().detail, /주행 중에도/);

  const failed = show({ failed: "b", failure: "build" });
  assert.deepEqual([failed.state, failed.tone, failed.apply, failed.cancel], ["준비 실패", "error", "다시 시도", "실패 기록 지우기"]);
  assert.match(failed.detail, /젯슨에 맞게 만들기.*N16 Nav/);
  // Nothing to retry when no server has the file.
  assert.deepEqual([show({ failed: "c", failure: "download" }).apply, card().cancel], ["", "실패 기록 지우기"]);
  assert.match(card().detail, /받을 수 있는 서버가 없는/);
});

test("heat, faults, updates and a lost link are not mixed up", () => {
  const { context, card } = panel();
  const show = (s, l) => { context.updateJetsonPanel(answer(s, l)); return card(); };
  const hot = show({ active: "a" }, { health: { fresh: true, severity: "warning", temp_c: 95.2 } });
  assert.deepEqual([hot.state, hot.tone], ["사용 중 · 95.2 °C", "warning"]);
  assert.match(show({ active: "a" }, { health: { fresh: false } }).state, /온도 확인 안 됨/);
  const fault = show({}, { style: "error", detail: "engine crashed" });
  assert.deepEqual([fault.state, fault.tone, fault.amount], ["오류", "error", "engine crashed"]);
  const update = show({}, { state: "updating", update: { state: "downloading", fraction: 0.379 } });
  assert.deepEqual([update.state, update.tone, update.amount], ["업데이트 내려받는 중 37%", "running", ""]);
  assert.equal(show({}, { state: "updating", update: { state: "failed", fraction: null } }).tone, "error");
  const lost = show({}, { fresh: false, state: "disconnected" });
  assert.deepEqual([lost.state, lost.tone], ["연결 안 됨", "error"]);
  assert.match(lost.detail, /내장 모델/);
  for (const state of ["retrying", "connecting"]) {
    const off = show({}, { state, unanswered: "off", detail: "HELLO timeout" });
    assert.deepEqual([off.state, off.tone, off.amount], ["젯슨이 부팅되지 않음", "error", ""]);
    assert.match(off.detail, /QSPI.*젯슨 SSD 만들기/);
    assert.equal(show({}, { state, unanswered: "silent" }).state, "젯슨이 응답하지 않음");
  }
  assert.equal(show({}, { state: "retrying", fresh: false, unanswered: "off" }).state, "연결 안 됨");
  assert.deepEqual(show({ active: "a" }, { unanswered: null }), show({ active: "a" }, {}));
  // An older Jetson keeps the model it has.
  const old = show({ compatible: false }, { model: "Cinque v2" });
  assert.equal(old.name, "Cinque v2");
  assert.match(old.detail, /예전 방식/);
});

test("the list marks models that switch at once and models no server has", () => {
  const { context, options, el } = panel();
  context.updateJetsonPanel(answer());
  assert.deepEqual(options().map((o) => [o.value, o.textContent, o.disabled]), [["", "모델을 고르세요", true],
    ["a", "N16 Nav · 바로 전환", false], ["c", "LS2 Nav L10B · 받을 수 없음", true], ["b", "Springbok", false]]);
  // An engine already on the Jetson needs no file from a server.
  context.updateJetsonPanel(answer({ cached: ["c"] }));
  assert.equal(options().find((o) => o.value === "c").disabled, false);
  context.updateJetsonPanel(answer({ compatible: false }));
  assert.equal(el("jetsonModelChange").hidden, true);
});

test("a pick stays through polls, asks once, and is sent with the token", async () => {
  const { context, el, card, pick, sent } = panel();
  context.updateJetsonPanel(answer({ active: "a" }));
  pick("b");
  assert.equal(card().apply, "적용");
  assert.match(card().state, /Springbok/);
  assert.match(card().amount, /처음 한 번 내려받고 변환/);
  context.updateJetsonPanel(answer({ active: "a", gpu_ms: 19 }));
  assert.equal(el("jetsonModelSelect").value, "b");
  let asked = "";
  context.appConfirm = async (words) => { asked = words; return false; };
  await el("btnJetsonModelApply").onclick();
  assert.match(asked, /Springbok[\s\S]*766 MB/);
  assert.deepEqual([sent.length, card().apply], [0, "적용"]);
  context.appConfirm = async () => true;
  context.requestJson = async (url, options) => { sent.push({ url, csrf: options.headers["X-HL-CSRF"], ...JSON.parse(options.body) }); return { selection: { ...selection, pending: "b" } }; };
  await el("btnJetsonModelApply").onclick();
  assert.deepEqual([card().name, card().state, card().cancel], ["Springbok", "정차하면 준비", "바꾸기 취소"]);
  context.requestJson = async (url, options) => { sent.push({ url, csrf: options.headers["X-HL-CSRF"], ...JSON.parse(options.body) }); return { selection }; };
  await el("btnJetsonModelCancel").onclick();
  assert.equal(card().cancel, "");
  assert.deepEqual(sent, ["b", null].map((sha) => ({ url: "/api/remote_support", csrf: "test", confirmed: true, action: "jetson-model", sha })));
});

test("the question says when it switches", async () => {
  const { context } = panel();
  const asked = [];
  context.appConfirm = async (words) => { asked.push(words); return false; };
  for (const cached of [["a"], ["a", "b"]]) {
    context.updateJetsonPanel(answer({ cached }));
    await context.submitJetsonChoice("b");
  }
  assert.ok(asked[0].includes(strings.jetson_model_confirm_when) && !asked[0].includes(strings.jetson_model_confirm_when_here));
  assert.ok(asked[1].includes(strings.jetson_model_confirm_when_here) && asked[1].includes(strings.jetson_model_confirm_cached));
});

test("a model whose engine disappears behind the dialog is not sent", async () => {
  const { context, el, pick, sent } = panel();
  context.updateJetsonPanel(answer({ cached: ["a", "c"] }));
  pick("c");
  context.appConfirm = async () => { context.updateJetsonPanel(answer({ cached: ["a"] })); return true; };
  await context.submitJetsonChoice("c");
  assert.equal(sent.length, 0);
  assert.equal(el("btnJetsonModelApply").hidden, true);
});

test("a choice that is made ready beside the present model says that driving goes on", () => {
  const { context, card } = panel();
  const show = (s) => { context.updateJetsonPanel(answer({ pending: "b", active: "a", ...s })); return card(); };
  const building = show({ work: { sha: "b", stage: "build", fraction: 0.5 } });
  assert.deepEqual([building.name, building.state, building.tone, building.cancel], ["Springbok", "젯슨에 맞게 만드는 중 50%", "running", "바꾸기 취소"]);
  assert.match(building.detail, /N16 Nav.*계속 주행/);
  assert.equal(show({ work: { sha: "b", stage: "offline", fraction: null } }).state, "인터넷 연결을 기다리는 중");
  // Work on another model, or none yet, is not this one's.
  assert.equal(show({ work: { sha: "c", stage: "build", fraction: 0.5 } }).state, "정차하면 준비");
  assert.equal(show({ work: null }).state, "정차하면 준비");
  // The daemon's own word counts for more: it is loading.
  assert.equal(show({ stage: "load", fraction: null, work: { sha: "b", stage: "build", fraction: 0.5 } }).name, "Springbok");
  assert.match(show({ pending: "", failed: "b", failure: "memory" }).detail, /젯슨 메모리/);
});

test("a model is made ready ahead of time, listed, tried again and dropped", async () => {
  const { context, el, pick, ahead, sent } = panel();
  const button = el("btnJetsonModelAhead");
  context.updateJetsonPanel(answer());
  assert.deepEqual([button.hidden, ahead()], [true, []]);
  pick("b");
  assert.deepEqual([button.hidden, button.textContent, button.disabled], [false, "미리 받기", false]);
  const asked = [];
  context.appConfirm = async (text) => { asked.push(text); return true; };
  await button.onclick();
  assert.deepEqual(sent, [{ url: "/api/remote_support", csrf: "test", confirmed: true, action: "jetson-model-ahead", sha: "b", wanted: true }]);
  assert.match(asked[0], /Springbok.*그대로[\s\S]*766 MB[\s\S]*LTE[\s\S]*P에서/);
  const rows = (...list) => { context.updateJetsonPanel(answer({ ahead: list[0], work: list[1] })); return ahead(); };
  assert.deepEqual(rows([{ sha: "b", failed: "", here: false }]), [["Springbok", "차례를 기다리는 중", "", "빼기"]]);
  assert.deepEqual(rows([{ sha: "b", failed: "", here: true }]), [["Springbok", "내려받음 · 젯슨이 연결되고 P일 때 만듭니다", "", "빼기"]]);
  assert.deepEqual(rows([{ sha: "b", failed: "" }], { sha: "b", stage: "download", fraction: 0.43 }), [["Springbok", "내려받는 중 43%", "is-running", "빼기"]]);
  assert.deepEqual(rows([{ sha: "b", failed: "disk" }]), [["Springbok", "'젯슨 저장 공간' 단계에서 실패", "is-failed", "다시", "빼기"]]);
  pick("b");
  assert.equal(button.hidden, false);   // failed: may be asked for again
  rows([{ sha: "b", failed: "" }]);
  pick("b");
  assert.equal(button.hidden, true);
  await el("jetsonModelsAhead").rows[0].rows[1].onclick();
  assert.deepEqual([sent.at(-1).sha, sent.at(-1).wanted, asked.length], ["b", false, 1]);   // dropping it asks nothing
  // One that is chosen has its state on the card.
  context.updateJetsonPanel(answer({ pending: "b", ahead: [{ sha: "b", failed: "" }] }));
  assert.deepEqual(ahead(), []);
});

test("a model that is there already, or that no server has, is not offered ahead", () => {
  const { context, el, pick } = panel();
  context.updateJetsonPanel(answer({ cached: ["a", "b"], approved: "a" }));
  pick("b");
  assert.equal(el("btnJetsonModelAhead").hidden, true);
  assert.equal(el("btnJetsonModelApply").hidden, false);
  pick("c");
  assert.equal(el("btnJetsonModelAhead").hidden, true);
});

test("a failed request keeps the name but no old state", async () => {
  const { context, card, el } = panel();
  context.syncJetsonPanel(true, { ...status, jetson: { active: "N16 Nav" } });
  context.updateJetsonPanel(answer({ active: "a", gpu_ms: 19 }));
  context.getJson = async () => { throw new Error("offline"); };
  vm.runInContext("jetsonPanelLoading = false", context);
  await context.refreshJetsonPanel();
  assert.deepEqual([card().name, card().state, card().detail], ["N16 Nav", "상태를 불러오지 못했습니다", "offline"]);
  assert.equal(el("jetsonModelChange").hidden, true);
});

test("the connection row lists the facts, and hides them when the link is gone", () => {
  const { context, el, facts } = panel();
  context.syncJetsonPanel(true, status);
  context.updateJetsonPanel(answer({}, { hud_connected: true }, { ssh: { connected: true, hostname: "orin" } }));
  assert.equal(el("jetsonLinkPanel").hidden, true);
  el("btnJetsonLink").onclick();
  assert.deepEqual({ ...facts() }, { 연결: "USB 직접 연결 · V3", 기기: "Orin NX · TensorRT 10.3.0", 온도: "58.3 °C", 주소: "192.0.2.2",
    인터넷: "콤마 인터넷을 나눠 쓰는 중", 계기판: "젯슨에 연결됨", SSH: "연결됨 · orin" });
  assert.equal(el("jetsonLinkSub").textContent, "연결됨 · Orin NX · 58.3 °C");
  assert.equal(el("jetsonLinkUsb").hidden, true);
  assert.equal(el("btnJetsonLinkCheck").disabled, false);
  context.syncJetsonPanel(true, { jetlink: { label: "jetSON", state: "disconnected", severity: "error" } });
  context.updateJetsonPanel(answer({}, { fresh: false, state: "disconnected" }, { paired: false }));
  assert.deepEqual({ ...facts() }, { 연결: "연결 안 됨", SSH: "등록되지 않음" });
  assert.equal(el("jetsonLinkSub").textContent, "연결 안 됨");
  assert.equal(el("btnJetsonLinkCheck").disabled, true);
});

test("a sleeping Jetson is no lost one and can be woken", async () => {
  const { context, card, el, facts, sent } = panel();
  const nap = { minutes: 10, asleep: true, why: null };
  context.syncJetsonPanel(true, { jetlink: { label: "jetSON", state: "waiting", severity: "unknown", asleep: true } });
  context.updateJetsonPanel(answer({ compatible: false }, { state: "waiting" }, { nap }));
  assert.deepEqual([card().state, card().detail], ["절전 중", "차 잠금을 풀거나 문을 열거나 시동을 걸면 깨어납니다."]);
  assert.equal(el("jetsonLinkSub").textContent, "절전 중");
  assert.equal(el("jetsonModelChange").hidden, true);
  const button = el("btnJetsonModelApply");
  assert.deepEqual([button.hidden, button.textContent, button.disabled], [false, "깨우기", false]);
  await button.onclick();
  assert.deepEqual(sent, [{ url: "/api/remote_support", csrf: "test", confirmed: true, action: "jetson-wake" }]);
  el("btnJetsonLink").onclick();
  assert.equal(facts()["절전"], "절전 중");
  const said = (why, minutes = 10) => { context.updateJetsonPanel(answer({}, {}, { nap: { minutes, asleep: false, why } })); return facts()["절전"]; };
  assert.equal(said(null), "시동을 끄고 10분 뒤");
  assert.equal(said("panel"), "계기판을 쓰는 중이라 미룸");
  assert.match(said("firmware"), /펌웨어/);
  assert.match(said("stuck"), /잠들지 못해 껐음/);
  assert.equal(said("error"), "잠들지 못해서 다시 시도하는 중");
  assert.equal(said(null, 0), undefined);
  assert.equal(card().state.includes("절전"), false);
});

test("a sleeping Jetson can be asked for a model right away", async () => {
  const { context, card, el, facts, pick, options, sent } = panel();
  const nap = { minutes: 10, asleep: true, why: null, errand: false }, gone = { ready: null, loaded: null };
  const show = (s = {}, more = {}) => { context.updateJetsonPanel(answer({ ...gone, ...s }, { state: "waiting" }, { nap: { ...nap, ...more } })); return card(); };
  let asked = "";
  context.appConfirm = async (words) => { asked = words; return true; };
  context.syncJetsonPanel(true, { jetlink: { label: "jetSON", state: "waiting", severity: "unknown", asleep: true } });
  assert.deepEqual([show().name, card().state, card().apply, el("jetsonModelChange").hidden], ["N16 Nav", "절전 중", "깨우기", false]);
  assert.equal(options().length, 4);

  pick("b");
  assert.deepEqual([card().apply, el("btnJetsonModelAhead").hidden, card().detail], ["적용", false, strings.jetson_model_asleep_work]);
  await el("btnJetsonModelAhead").onclick();
  assert.ok(asked.endsWith(strings.jetson_model_asleep_work));
  pick("b");
  await el("btnJetsonModelApply").onclick();
  assert.match(asked, /Springbok/);
  assert.ok(asked.includes(strings.jetson_model_asleep_work) && !asked.includes(strings.jetson_model_confirm_when));
  assert.deepEqual(sent.map(({ action, sha }) => [action, sha]), [["jetson-model-ahead", "b"], ["jetson-model", "b"]]);

  assert.deepEqual([show({ pending: "b" }).name, card().state, card().tone, card().apply, card().cancel], ["Springbok", "깨우는 중", "running", "", "바꾸기 취소"]);
  assert.match(show({ pending: "b", work: { sha: "b", stage: "download", fraction: 0.5 } }).state, /50%/);  // still downloading
  assert.equal(el("btnJetsonModelWake").hidden, true);
  vm.runInContext("var real = Date.now; Date.now = () => real() + 20000", context);  // An hour without progress, say: it does not wake for that again.
  assert.deepEqual([show({ pending: "b" }).state, card().cancel, el("btnJetsonModelWake").hidden, el("btnJetsonModelWake").textContent], ["절전 중", "바꾸기 취소", false, "깨우기"]);
  // Its download has been standing still for an hour, but the comma still tries.
  assert.equal(show({ pending: "b", work: { sha: "b", stage: "download", fraction: .4 } }).cancel, "바꾸기 취소");
  assert.equal(el("btnJetsonModelWake").hidden, false);
  await el("btnJetsonModelWake").onclick();
  assert.deepEqual(sent.pop().action, "jetson-wake");
  vm.runInContext("Date.now = real", context);
  assert.deepEqual([show({ failed: "b", failure: "build" }).state, card().apply, card().cancel, el("btnJetsonModelWake").hidden], ["준비 실패", "다시 시도", "실패 기록 지우기", false]);
  await el("btnJetsonModelApply").onclick();
  assert.deepEqual([sent.at(-1).action, sent.at(-1).sha], ["jetson-model", "b"]);
  show();
  await el("btnJetsonModelApply").onclick();
  assert.equal(sent.at(-1).action, "jetson-wake");

  el("btnJetsonLink").onclick();
  context.updateJetsonPanel(answer({}, {}, { nap: { ...nap, asleep: false, errand: true } }));
  assert.equal(facts()["절전"], "하던 일이 끝나면 다시 잠");
  assert.equal(card().state, "준비 완료");
});

test("a comma that never saw a Jetson has no connection row", () => {
  const { context, el } = panel();
  context.syncJetsonPanel(false, { jetlink: { label: "iOS", state: "ready", severity: "ok" } });
  assert.equal(el("btnJetsonLink").hidden, true);
  context.syncJetsonPanel(false, { jetlink: { label: "jetSON", state: "waiting", severity: "unknown" } });
  assert.equal(el("btnJetsonLink").hidden, true);
  context.syncJetsonPanel(false, status);
  assert.equal(el("btnJetsonLink").hidden, false);
});

test("late answers do not touch another page", () => {
  const { context, el } = panel();
  context.CURRENT_PAGE = "drive";
  context.updateJetsonPanel(answer({ active: "a" }));
  assert.equal(el("jetsonModelName").textContent, "");
});

test("a navigation model without a road map says where to get it", () => {
  const { context, card } = panel();
  const show = (s, rest) => { context.updateJetsonPanel(answer(s, {}, rest)); return card().detail; };
  assert.match(show({ active: "a" }, { road_map_missing: true }), /도로 지도.*내비 지도/);
  assert.equal(show({ active: "a" }, { road_map_missing: false }), "");
  assert.equal(show({ active: "b", ready: "b", approved: "b" }, { road_map_missing: true }), "");
  assert.doesNotMatch(show({ pending: "b" }, { road_map_missing: true }), /도로 지도/);
});
