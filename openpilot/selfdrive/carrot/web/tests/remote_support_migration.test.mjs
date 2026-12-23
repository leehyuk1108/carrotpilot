import assert from "node:assert/strict";
import { readFileSync, existsSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");

test("device support panels load before their binders without restoring retired bundles", () => {
  const html = read("index.html");
  for (const name of ["remote_support", "jetson"]) {
    assert.ok(html.indexOf(`/js/pages/${name}.js`) > 0);
    assert.ok(html.indexOf(`/js/pages/${name}.js`) < html.indexOf("/js/pages/setting_device_actions.js"));
  }
  assert.ok(html.includes('/css/pages/remote_support.css'));
  assert.ok(html.includes('/js/generated/logs.js'));
  assert.ok(html.includes('/css/generated/settings.css'));
  for (const name of ["css/pages/settings/base.css", "css/pages/settings/device.css", "css/pages/settings/panels.css", "js/pages/logs/dashcam.js"]) {
    assert.equal(existsSync(new URL(`../${name}`, import.meta.url)), false);
  }
});

function panelContext() {
  const elements = new Map();
  const element = (id) => {
    if (!elements.has(id)) elements.set(id, { textContent: "", disabled: false, hidden: false, dataset: {}, removeAttribute() {} });
    return elements.get(id);
  };
  const context = vm.createContext({
    URL, document: { hidden: false, addEventListener() {}, getElementById: element, querySelectorAll: () => [] },
    CURRENT_PAGE: "tools",
    clearTimeout() {}, setTimeout() {},
  });
  for (const name of ["remote_support", "jetson"]) vm.runInContext(read(`js/pages/${name}.js`), context);
  return { context, element };
}

test("the login link allowlist rejects injected origins and credentials", () => {
  const { context } = panelContext();
  for (const url of ["javascript:alert(1)", "http://login.tailscale.com/a/x", "https://login.tailscale.com.evil.test/a/x", "https://user@login.tailscale.com/a/x"]) {
    assert.equal(context.remoteLoginUrl(url), "");
  }
  assert.equal(context.remoteLoginUrl("https://login.tailscale.com/a/test-only"), "https://login.tailscale.com/a/test-only");
});

test("Jetson panel clears stale health and disables unpaired management", () => {
  const { context, element } = panelContext();
  context.updateJetsonPanel({ supported: true, paired: true, jetlink: {
    active: true, fresh: true, badge: "jetSON", hud_connected: true,
    health: { fresh: true, temp_c: 42, addresses: ["192.0.2.2"] },
  } });
  assert.match(element("jetsonTemp").textContent, /42/);
  assert.equal(element("jetsonIps").textContent, "192.0.2.2");
  assert.equal(element("jetsonCheck").disabled, false);
  context.updateJetsonPanel({ supported: false, paired: false, jetlink: { health: { fresh: false, temp_c: 42, addresses: ["192.0.2.2"] } } });
  assert.doesNotMatch(element("jetsonTemp").textContent, /42/);
  assert.doesNotMatch(element("jetsonIps").textContent, /192/);
  assert.equal(element("jetsonCheck").disabled, true);
  assert.equal(element("jetsonApply").disabled, true);
});

test("late panel responses do not modify the next view", () => {
  const { context, element } = panelContext();
  element("jetsonModelPanel").hidden = true;
  context.updateJetsonPanel({ jetlink: { badge: "jetSON ERROR" } });
  assert.equal(element("jetsonBadge").textContent, "");
  element("jetsonModelPanel").hidden = false;
  context.CURRENT_PAGE = "drive";
  context.updateJetsonPanel({ jetlink: { badge: "jetSON ERROR" } });
  assert.equal(element("jetsonBadge").textContent, "");
});

test("both USB wirings count as a connected V3 Jetson", () => {
  for (const [transport, badge, line] of [["usb", /^USB V3 연결됨$/, /^USB · 프로토콜 3$/], ["host", /콤마 호스트/, /콤마 호스트.*프로토콜 3/], ["ios", /연결 대기/, /^IOS/]]) {
    const { context, element } = panelContext();
    element("jetsonChoice").options = [true];
    context.updateJetsonPanel({ supported: true, selection: { models: [], compatible: true, stage: "waiting" },
      jetlink: { fresh: true, transport, protocol: 3, health: {} } });
    assert.match(element("jetsonBadge").textContent, badge);
    assert.match(element("jetsonTransport").textContent, line);
    assert.equal(/주행 모델 선택을 기다리고/.test(element("jetsonDetail").textContent), transport !== "ios");
  }
});

test("USB V3 enrollment stays separate from legacy USB management and clears stale Internet status", () => {
  const { context, element } = panelContext();
  const state = { supported: true, paired: true, v3_paired: true, usb_internet: true, jetlink: {},
    settings: { usb_management: false }, ssh: { connected: true, transport: "USB V3", hostname: "orin" } };
  context.updateJetsonPanel(state);
  assert.match(element("jetsonUsb").textContent, /인터넷 공유 중/);
  assert.match(element("jetsonSsh").textContent, /USB V3.*orin/);
  assert.equal(element("jetsonCheck").disabled, false);
  assert.equal(element("jetsonUsbEnabled").checked, false);
  context.updateJetsonPanel({ ...state, usb_internet: false, ssh: { connected: false } });
  assert.doesNotMatch(element("jetsonUsb").textContent, /공유 중/);
  assert.doesNotMatch(element("jetsonSsh").textContent, /orin/);
});

test("Jetson selector keeps an unsaved pick across polling, distinguishes ready from active and cancels without a URL", async () => {
  const { context, element } = panelContext();
  const picker = element("jetsonChoice");
  picker.options = [true];
  const selection = { models: [{ sha: "a", name: "N16 Nav", size: 810000000, nav: true },
    { sha: "b", name: "Springbok", size: 766000000, nav: false }], approved: "a", compatible: true, ready: "a" };
  const state = { supported: true, csrf: "test", selection, jetlink: { active: true, model: "old" } };
  context.updateJetsonPanel(state);
  assert.equal(picker.value, "a");
  assert.equal(element("jetsonReady").textContent, "N16 Nav");
  assert.equal(element("jetsonActive").textContent, "사용 안 함");
  let finishPoll;
  context.getJson = () => new Promise((resolve) => { finishPoll = resolve; });
  context.bindJetsonPanel({ querySelector: (key) => element(key.slice(1)) });
  picker.value = "b";
  picker.onchange();
  context.updateJetsonPanel({ ...state, selection: { ...selection, active: "a", gpu_ms: 19 } });
  assert.equal(picker.value, "b");
  assert.match(element("jetsonActive").textContent, /N16 Nav .*19.0 ms/);
  assert.match(element("jetsonChoiceInfo").textContent, /766 MB/);
  const sent = [];
  context.appConfirm = async () => true;
  context.requestJson = async (path, options) => {
    assert.equal(path, "/api/remote_support");
    assert.equal(options.headers["X-HL-CSRF"], "test");
    const body = JSON.parse(options.body);
    sent.push(body);
    return { selection: { ...selection, pending: body.sha } };
  };
  await context.submitJetsonChoice("b");
  finishPoll(state);
  await new Promise((resolve) => setImmediate(resolve));
  assert.equal(element("jetsonPending").textContent, "Springbok");
  assert.equal(element("jetsonCancel").hidden, false);
  await context.submitJetsonChoice(null);
  assert.equal(element("jetsonCancel").hidden, true);
  assert.deepEqual(sent, ["b", null].map((sha) => ({ action: "jetson-model", confirmed: true, sha })));
  context.getJson = async () => { throw new Error("offline"); };
  await context.refreshJetsonPanel();
  for (const id of ["jetsonReady", "jetsonActive", "jetsonPending", "jetsonChoiceStatus"]) {
    assert.equal(element(id).textContent, "현재 데이터 없음");
  }
});

test("Jetson selector marks engines that switch at once and models whose source is gone", () => {
  const { context, element } = panelContext();
  const picker = element("jetsonChoice");
  picker.options = ["", "a", "b", "c"].map((value) => ({ value, textContent: value, disabled: false }));
  const models = [{ sha: "a", name: "N16 Nav", size: 810000000, nav: true }, { sha: "b", name: "Impala", size: 766000000, nav: false },
    { sha: "c", name: "LS2 Nav L10B", size: 793000000, nav: true, unavailable: true }];
  const selection = { models, compatible: true, cached: ["a"], failed: "c", failure: "download" };
  context.updateJetsonPanel({ supported: true, selection, jetlink: {} });
  assert.deepEqual(picker.options.map((o) => o.textContent), ["", "N16 Nav · 바로 전환", "Impala", "LS2 Nav L10B · 받을 수 없음"]);
  assert.deepEqual(picker.options.map((o) => o.disabled), [false, false, false, true]);
  assert.equal(element("jetsonSchedule").disabled, true);
  assert.equal(element("jetsonCancel").hidden, false);
  assert.match(element("jetsonChoiceStatus").textContent, /받을 수 있는 서버가 없는 .*다른 모델을 골라/);
  context.updateJetsonPanel({ supported: true, selection: { ...selection, failed: "b" }, jetlink: {} });
  assert.match(element("jetsonChoiceStatus").textContent, /Impala 준비 실패 · 다운로드 단계/);
  assert.match(element("jetsonChoiceInfo").textContent, /처음 한 번 내려받고 변환/);
  // An engine already on the Jetson needs no upstream file.
  context.updateJetsonPanel({ supported: true, selection: { ...selection, cached: ["c"], failed: null, approved: "c" }, jetlink: {} });
  assert.equal(picker.options[3].disabled, false);
  assert.equal(element("jetsonSchedule").disabled, false);
  assert.match(element("jetsonChoiceInfo").textContent, /바로 전환/);
});

test("a model whose engine disappears behind the dialog is not scheduled", async () => {
  const { context, element } = panelContext();
  element("jetsonChoice").options = [true];
  const models = [{ sha: "c", name: "LS2 Nav L10B", size: 793000000, nav: true, unavailable: true }];
  const state = (cached) => ({ supported: true, csrf: "test", selection: { models, compatible: true, cached }, jetlink: {} });
  context.updateJetsonPanel(state(["c"]));
  let sent = 0;
  context.requestJson = async () => { sent += 1; return { selection: state(["c"]).selection }; };
  context.appConfirm = async () => { context.updateJetsonPanel(state([])); return true; };
  await context.submitJetsonChoice("c");
  assert.equal(sent, 0);
  context.updateJetsonPanel(state(["c"]));
  context.appConfirm = async () => true;
  await context.submitJetsonChoice("c");
  assert.equal(sent, 1);
});

test("a connected V3 Jetson with an old temperature is not shown as healthy", () => {
  const { context, element } = panelContext();
  element("jetsonChoice").options = [true];
  const show = (badge) => context.updateJetsonPanel({ supported: true, selection: { models: [], compatible: true },
    jetlink: { fresh: true, transport: "usb", protocol: 3, badge, health: { severity: "unknown" } } });
  show("jetSON DATA?");
  assert.equal(element("jetsonBadge").textContent, "jetSON DATA?");
  show("jetSON 모델 준비 중");
  assert.equal(element("jetsonBadge").textContent, "USB V3 연결됨");
});
