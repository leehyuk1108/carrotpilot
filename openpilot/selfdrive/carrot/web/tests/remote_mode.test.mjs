import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

import { createTraverseLiveContent } from "../src/features/drive/contents/traverse_live/content.js";

// Pages opened through remote access: only the drive tab's live views stay away (server/remote_gate.py REMOTE_BLOCKED).
const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");

function page(remoteAccess) {
  const added = [], classes = new Set(), heard = {};
  const overlay = { appendChild: (el) => added.push(el) };
  const document = {
    readyState: "complete", documentElement: { classList: { add: (name) => classes.add(name) } },
    getElementById: (id) => (id === "visionStartOverlay" ? overlay : null), createElement: (tag) => ({ tag }),
  };
  let language = "ko";
  const context = vm.createContext({ document, getUIText: (key) => `${language}:${key}` });
  context.window = context;
  context.addEventListener = (name, call) => { heard[name] = call; };
  context.__CARROT_BOOTSTRAP__ = { remoteAccess };
  vm.runInContext(read("js/pages/remote_mode.js"), context);
  return { context, added, classes, speak(next) { language = next; heard["carrot:languagechange"]?.(); } };
}

test("the start screen says where to watch instead of offering the views", () => {
  const { context, added, classes, speak } = page(true);
  assert.equal(context.carrotRemoteVisionBlocked(), true);
  assert.ok(classes.has("carrot-remote-access"));
  assert.deepEqual(added.map((el) => [el.className, el.textContent]), [["vision-start-overlay__remote", "ko:remote_access_drive_views"]]);
  speak("en");
  assert.equal(added[0].textContent, "en:remote_access_drive_views");
  assert.match(read("css/pages/drive.css"), /\.carrot-remote-access \.vision-start-overlay > :not\(\.vision-start-overlay__remote\) \{\s*display: none !important;/);
  for (const language of ["ko", "en", "zh"]) assert.match(read(`js/translations/${language}.js`), /remote_access_drive_views: "[^"]{20,}"/);
});

test("a page on the comma's own network is left alone", () => {
  const { context, added, classes } = page(false);
  assert.equal(context.carrotRemoteVisionBlocked(), false);
  assert.deepEqual([added.length, classes.size], [0, 0]);
});

test("the other features do not close themselves remotely", () => {
  for (const path of ["js/pages/jetson_setup.js", "js/realtime/replay_client.js", "src/features/settings/obd_devices.js",
    "src/features/settings/lowcan_board.js", "src/features/settings/signal_test.js", "src/features/intro/bt_live.js"]) {
    assert.doesNotMatch(read(path), /CARROT_REMOTE_ACCESS|remoteAccess|not_available_remotely/, path);
  }
});

test("the 3D view and the pretty mode do not start remotely", async () => {
  for (const remoteAccess of [true, false]) {
    const made = [];
    const element = (tag) => {
      const el = { tag, children: [], style: {}, dataset: {}, classList: { add() {}, remove() {}, toggle() {}, contains: () => false },
        append(...more) { this.children.push(...more); }, appendChild(one) { this.children.push(one); }, setAttribute() {}, removeAttribute() {},
        addEventListener(name, call) { this[`on_${name}`] = call; }, remove() {}, replaceChildren() {} };
      made.push(el);
      return el;
    };
    const doc = { createElement: element, querySelectorAll: () => [], addEventListener() {}, removeEventListener() {}, documentElement: element("html"),
      getElementById: () => null, head: element("head") };
    const target = { document: doc, __CARROT_BOOTSTRAP__: { remoteAccess }, addEventListener() {}, removeEventListener() {},
      getUIText: (key, fallback) => fallback, setTimeout: () => 0, clearTimeout() {} };
    const content = createTraverseLiveContent({ target, driveContentApi: { create: (_id, spec) => spec } });
    content.mount(element("div"));
    const buttons = made.filter((el) => el.tag === "button" && /3D View|Pretty mode/.test(el.textContent || ""));
    const message = made.find((el) => el.className === "ctl-panel__message");
    assert.equal(buttons.length, 2);
    assert.deepEqual(buttons.map((el) => Boolean(el.hidden)), [remoteAccess, remoteAccess]);
    assert.equal(/remote access/.test(message.textContent), remoteAccess);
    for (const button of buttons) button.on_click();
    assert.equal(content.status().loading, !remoteAccess);
  }
});

// Settings → Device → Remote access, driven through its own buttons.
async function managePanel(remoteAccess, answer) {
  const elements = {}, asked = [], moved = [];
  const element = (id) => elements[id] ||= { id, hidden: false, disabled: false, textContent: "", value: "", dataset: {}, appendChild() {},
    addEventListener(_name, call) { this.click = () => call({ currentTarget: this }); } };
  const request = async (url) => {
    asked.push(url);
    const reply = answer(url);
    if (reply.error) throw Object.assign(new Error(reply.error), { status: reply.status, payload: reply });
    return reply;
  };
  const context = vm.createContext({ CARROT_REMOTE_ACCESS: remoteAccess, getJson: request, requestJson: request, appConfirm: async () => true,
    document: { getElementById: element, createElement: () => ({}) }, setTimeout: (call) => { call(); return 0; }, clearTimeout() {} });
  context.window = { location: { replace: (to) => moved.push(to) } };
  vm.runInContext(read("js/pages/remote_access.js"), context);
  const panel = element("remoteAccessPanel");
  panel.querySelector = (selector) => element(selector.slice(1));
  context.bindRemoteAccessPanel({ querySelector: () => panel });
  await new Promise(setImmediate);
  return { element, elements, asked, moved, press: async (id) => { elements[id].click(); await new Promise(setImmediate); } };
}
const ON = { ok: true, enabled: true, has_password: true, sessions: 1 };

test("after turning it off remotely nothing is left to press, at home it can be turned on again", async () => {
  for (const remote of [true, false]) {
    const page = await managePanel(remote, (url) => (url.endsWith("/disable") ? { ...ON, enabled: false, sessions: 0 } : ON));
    assert.equal(page.elements.remoteAccessManage?.hidden || false, false);
    await page.press("remoteAccessToggle");
    assert.ok(page.asked.includes("/api/remote_access/disable"));
    assert.equal(page.elements.remoteAccessManage?.hidden || false, remote);
    assert.equal(page.elements.remoteAccessState.textContent, "꺼짐");
    assert.match(page.elements.remoteAccessMessage.textContent, remote ? /다시 켜려면/ : /^원격 접속을 껐습니다\.$/);
  }
});

test("an address the comma does not take changes from shows the way instead of a form that fails", async () => {
  const page = await managePanel(false, () => ({ error: "local_only", status: 403 }));
  assert.equal(page.elements.remoteAccessManage.hidden, true);
  assert.match(page.elements.remoteAccessMessage.textContent, /콤마의 IP 주소/);
  assert.equal(page.elements.remoteAccessError.textContent.trim(), "");
});

test("a new password and logging out everywhere lead a remote page to the login", async () => {
  for (const remote of [true, false]) {
    const page = await managePanel(remote, () => ON);
    for (const id of ["remoteAccessPassword", "remoteAccessPassword2"]) page.element(id).value = "long enough";
    await page.press("remoteAccessSetPassword");
    await page.press("remoteAccessLogoutAll");
    assert.deepEqual(page.moved, remote ? ["/remote/login", "/remote/login"] : []);
  }
});
