import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");
const OLD = "aaaaaaaaaaaa", NEW = "bbbbbbbbbbbb", NEWER = "cccccccccccc";

/* One browser tab. open() loads the page again with the storage of the tab, as a reload does. */
function tab({ storage = true } = {}) {
  const kept = new Map();
  const state = { reloads: 0, now: 100000, date: 1.8e12, server: OLD, status: 200 };
  function open(own = state.server) {
    const page = { shown: [], restored: [], state: null, classes: new Set(), body: new Set(), full: null, sound: false, toasts: [], listeners: {}, sends: [], windowListeners: {}, complete: true, bodies: [], raw: [], slow: false, settings: 0, wide: false };
    const classList = (set) => ({ contains: (name) => set.has(name) });
    const window = {
      __CARROT_BOOTSTRAP__: { serverVersion: own },
      location: { reload() { state.reloads += 1; } },
      history: { get state() { return page.state; }, replaceState(value) { page.state = value; } },
      dispatchEvent: (event) => { page.restored.push([event.type, event.state, page.state]); },
      fetch: () => new Promise((resolve, reject) => page.raw.push({ reject, resolve: (body) => resolve({ clone: () => ({ text: () => body }) }) })),
      CarrotWebSound: { isEnabled: () => page.sound },
      addEventListener: (name, run) => { (page.windowListeners[name] ||= []).push(run); },
      get sessionStorage() {
        if (!storage) throw new Error("denied");
        return { getItem: (key) => kept.get(key) ?? null, setItem: (key, value) => kept.set(key, value) };
      },
    };
    const context = vm.createContext({
      window, CURRENT_PAGE: "tools", performance: { now: () => state.now }, Date: { now: () => state.date },
      PopStateEvent: class { constructor(type, init) { Object.assign(this, { type, ...init }); } }, console,
      loadSettings: async () => { page.settings += 1; }, shouldUseSettingSplitLayout: () => page.wide,
      CURRENT_SETTING_TAB: "carrot", CURRENT_SETTING_DETAIL: null, CURRENT_DEVICE_GROUP: "Device", CURRENT_GROUP: null,
      setTimeout, document: { get readyState() { return page.complete ? "complete" : "interactive"; }, addEventListener: (name, run) => { page.listeners[name] = run; }, get fullscreenElement() { return page.full; },
        documentElement: { classList: classList(page.classes) }, body: { classList: classList(page.body) },
        querySelectorAll: (selector) => { page.selector = selector; return page.shown; } },
      getComputedStyle: (element) => ({ visibility: element.visibility || "visible" }),
      showAppToast: (words) => page.toasts.push(words), getUIText: (key) => key, getParamCommitter() {},
      fetch: (url, options) => {
        const answer = { ok: state.status === 200, status: state.status, headers: { get: (name) => (name === "X-HL-Version" ? state.server : null) },
          text: () => (options.method && page.slow ? new Promise((resolve) => page.bodies.push(() => resolve("{}"))) : Promise.resolve("{}")) };
        if (!options.method) return Promise.resolve(answer);
        return new Promise((resolve) => page.sends.push(() => resolve(answer)));
      },
    });
    vm.runInContext(read("js/shared/app_version.js"), context);
    vm.runInContext(read("js/shared/api.js"), context);
    page.version = window.CarrotAppVersion;
    page.window = window;
    page.press = (how = "pointerdown") => page.listeners[how]();
    page.input = (field) => page.listeners.input({ target: field });
    page.poll = () => vm.runInContext('getJson("/api/support_terminal/status").catch(() => {})', context);
    page.post = () => vm.runInContext('postJson("/api/param_set", {}).catch(() => {})', context);
    page.go = (name) => { context.CURRENT_PAGE = name; };
    page.set = (values) => Object.assign(context, values);
    page.load = () => { for (const run of page.windowListeners.load || []) run(); };
    return page;
  }
  return { state, open, kept };
}

test("a page of the running version stays", async () => {
  const { state, open } = tab();
  const page = open();
  await page.poll();
  page.load();
  assert.equal(state.reloads, 0);
  assert.equal(page.version.page(), "");
  assert.deepEqual(page.toasts, []);
});

test("after an update the page opens again once, where it was, and says why", async () => {
  const { state, open } = tab();
  const before = open();
  before.go("tools");
  state.server = NEW;
  await before.poll();
  await before.poll();  // Another answer before the page is gone
  assert.equal(state.reloads, 1);
  const after = open();
  assert.equal(after.version.page(), "tools");
  after.load();
  assert.deepEqual(after.toasts, ["app_updated"]);
  await after.poll();
  assert.equal(state.reloads, 1);
  const later = open();  // The owner reloads: nothing of that is left.
  later.load();
  assert.equal(later.version.page(), "");
  assert.deepEqual(later.toasts, []);
});

test("an error answer names the version too", async () => {
  const { state, open } = tab();
  const page = open();
  Object.assign(state, { server: NEW, status: 403 });
  await page.poll();
  assert.equal(state.reloads, 1);
});

test("every later update, and one that was taken back, opens it again", async () => {
  const { state, open } = tab();
  for (const [index, version] of [NEW, NEWER, NEW].entries()) {
    const page = open();
    state.server = version;
    await page.poll();
    assert.equal(state.reloads, index + 1);
  }
});

test("it never goes round in circles", async () => {
  const { state, open } = tab();
  state.server = NEW;
  await open(OLD).poll();
  await open(OLD).poll();  // An old copy came back.
  await open(OLD).poll();
  assert.equal(state.reloads, 1);
  const closed = tab({ storage: false });
  closed.state.server = NEW;
  await closed.open(OLD).poll();
  assert.equal(closed.state.reloads, 0);
});

test("without a version on either side nothing happens", async () => {
  const { state, open } = tab();
  await open("").poll();
  state.server = null;
  await open(OLD).poll();
  assert.equal(state.reloads, 0);
});

test("it waits while something would be lost, and comes after it", async () => {
  const hidden = { getClientRects: () => [] }, dialog = { getClientRects: () => [1] };
  const cases = {
    dialog: [(page) => { page.shown = [dialog]; }, (page) => { page.shown = [hidden, { ...dialog, visibility: "hidden" }]; }],
    locked: [(page) => page.body.add("dialog-open"), (page) => page.body.clear()],
    terminal: [(page) => page.go("terminal"), (page) => page.go("logs")],
    full: [(page) => { page.full = {}; }, (page) => { page.full = null; }],
    pinned: [(page) => page.classes.add("has-drive-slot-fullscreen"), (page) => page.classes.clear()],
    sound: [(page) => { page.sound = true; }, (page) => { page.sound = false; }],
  };
  for (const [name, [start, end]] of Object.entries(cases)) {
    const { state, open } = tab();
    const page = open();
    state.server = NEW;
    start(page);
    await page.poll();
    assert.equal(state.reloads, 0, name);
    end(page);
    await page.poll();
    assert.equal(state.reloads, 1, name);
  }
});

test("a row of writes is not cut", async () => {
  const { state, open } = tab();
  const page = open();
  state.server = NEW;
  const first = page.post(), second = page.post();
  await page.poll();
  page.sends[0]();
  await first;
  state.now += 60000;
  await page.poll();  // The second one still runs.
  assert.equal(state.reloads, 0);
  page.sends[1]();
  await second;
  await page.poll();
  state.now += 4900;
  await page.poll();
  assert.equal(state.reloads, 0);
  state.now += 200;
  await page.poll();
  assert.equal(state.reloads, 1);
});

test("a write counts until its whole answer was read, and one that a panel sends itself too", async () => {
  const slow = tab(), page = slow.open();
  slow.state.server = NEW;
  page.slow = true;
  const write = page.post();
  page.sends[0]();
  await new Promise(setImmediate);
  slow.state.now += 60000;
  await page.poll();
  assert.equal(slow.state.reloads, 0);
  page.bodies[0]();
  await write;
  slow.state.now += 5100;
  await page.poll();
  assert.equal(slow.state.reloads, 1);

  for (const end of ["resolve", "reject"]) {
    const { state, open } = tab();
    const other = open();
    state.server = NEW;
    let finish;
    const body = new Promise((resolve) => { finish = resolve; });
    other.press();
    state.now += 6000;  // The finger stays down.
    other.press("click");
    const request = other.window.fetch("/api/obd/device/pair", { method: "POST" }).catch(() => {});
    await other.poll();
    assert.equal(state.reloads, 0);
    other.raw[0][end](body);
    await request;
    state.now += 60000;
    await other.poll();
    if (end === "resolve") {
      assert.equal(state.reloads, 0);  // The panel still reads the answer.
      finish("{}");
    }
    await new Promise(setImmediate);
    await other.poll();
    assert.equal(state.reloads, 0);
    state.now += 5100;
    other.window.fetch("/api/obd/device", { cache: "no-store" });  // Reading holds nothing back.
    await other.poll();
    assert.equal(state.reloads, 1);
  }
  const alone = tab(), drive = alone.open();
  alone.state.server = NEW;
  drive.press();
  alone.state.now += 5000;
  drive.window.fetch("/api/carrot_navi/client_diagnostic", { method: "POST" });  // The page does that by itself.
  await drive.poll();
  assert.equal(alone.state.reloads, 1);
});

test("what was typed or chosen counts for a few minutes, also after the focus went on", async () => {
  const field = (more) => ({ tagName: "INPUT", type: "password", value: "secret", isConnected: true, getClientRects: () => [1], ...more });
  const select = { tagName: "SELECT", type: "select-one", value: "B" };
  for (const [touched, end] of [
    [field(), (item) => { item.value = ""; }], [field(), (item) => { item.isConnected = false; }], [field(), (item) => { item.getClientRects = () => []; }],
    [field({ tagName: "TEXTAREA" }), (item) => { item.value = ""; }], [field({ tagName: "DIV", isContentEditable: true }), (item) => { item.isConnected = false; }],
    [field(select), (item) => { item.isConnected = false; }], [field(select), (_, state) => { state.now += 5 * 60000; }],
  ]) {
    const { state, open } = tab();
    const page = open();
    state.server = NEW;
    page.input(touched);
    state.now += 1000;
    await page.poll();
    assert.equal(state.reloads, 0);
    state.status = 403;
    const refused = page.post();  // Something else was sent, or it failed: the choice is still there.
    page.sends[0]();
    await refused;
    state.now += 6000;
    await page.poll();
    assert.equal(state.reloads, 0);
    end(touched, state);
    await page.poll();
    assert.equal(state.reloads, 1);
  }
  const { state, open } = tab();
  const page = open();
  state.server = NEW;
  page.input(field({ type: "checkbox", value: "on" }));  // Those are sent at once.
  await page.poll();
  assert.equal(state.reloads, 1);
});

test("an answer of its own version makes way for the next update, and nothing opens it more than three times in ten minutes", async () => {
  const { state, open, kept } = tab();
  state.server = NEW;
  await open(OLD).poll();
  assert.equal(state.reloads, 1);
  state.server = OLD;
  await open(OLD).poll();
  state.server = NEW;
  await open(OLD).poll();
  assert.equal(state.reloads, 2);
  for (const answers of [(index) => [index % 2 ? NEW : NEWER], () => [OLD, NEW]]) {
    kept.clear();
    state.reloads = 0;
    for (let index = 0; index < 10; index += 1) {
      const page = open(OLD);
      for (const version of answers(index)) {
        state.server = version;
        await page.poll();
      }
    }
    assert.equal(state.reloads, 3);
    state.date += 11 * 60000;
    state.server = "dddddddddddd";
    await open(OLD).poll();
    assert.equal(state.reloads, 4);
  }
});

test("fields that are gone are let go of, and a note of another shape does no harm", async () => {
  const { state, open, kept } = tab();
  const page = open();
  const gone = { tagName: "INPUT", type: "range", isConnected: false, looks: 0 };
  Object.defineProperty(gone, "isConnected", { get() { this.looks += 1; return false; } });
  page.input(gone);
  for (let index = 0; index < 3; index += 1) page.input({ tagName: "INPUT", type: "range", isConnected: true, getClientRects: () => [1] });
  assert.equal(gone.looks, 1);
  kept.set("hl_app_version_reopened", '{"tries":1}');
  state.server = NEW;
  await page.poll();
  assert.equal(state.reloads, 1);
});

test("the menu inside the settings comes back", async () => {
  const view = { page: "setting", tab: "device", screen: "items", deviceGroup: "Network" };
  async function reopened(at, before = view, change = () => {}, wide = null, meanwhile = () => {}) {
    const { state, open } = tab();
    const page = open();
    if (wide) page.set(wide);
    page.wide = Boolean(wide);
    page.go(at);
    page.state = before;
    state.server = NEW;
    await page.poll();
    const after = open();
    after.go(at);
    change(after);
    after.complete = false;
    after.version.restore();  // By the start of the page
    await new Promise(setImmediate);
    assert.equal(after.restored.length, 0);
    meanwhile(after);
    after.load();
    await new Promise((resolve) => setTimeout(resolve, 5));
    return after;
  }
  const after = await reopened("setting");
  assert.equal(after.settings, 1);
  assert.deepEqual(JSON.parse(JSON.stringify(after.restored)), [["popstate", view, view]]);
  // Two columns: the history does not know the menu on the right.
  const stale = { page: "setting", screen: "items", group: "OLD" };
  const right = async (wide) => JSON.parse(JSON.stringify((await reopened("setting", stale, () => {}, wide)).restored[0][1]));
  assert.deepEqual(await right({ CURRENT_SETTING_TAB: "device", CURRENT_DEVICE_GROUP: "Network" }), view);
  assert.deepEqual(await right({ CURRENT_GROUP: "STEER", CURRENT_SETTING_DETAIL: "SteerRatio" }),
    { page: "setting", screen: "detail", group: "STEER", settingName: "SteerRatio" });
  assert.equal((await right({ CURRENT_GROUP: "STEER" })).screen, "items");
  assert.equal((await reopened("car", { page: "car", screen: "models", maker: "GM" })).restored.length, 1);
  assert.equal((await reopened("tools", { page: "tools" })).restored.length, 0);
  assert.equal((await reopened("setting", { page: "logs" })).restored.length, 0);
  assert.equal((await reopened("setting", null)).restored.length, 0);
  for (const act of [(page) => page.press(), (page) => page.press("keydown"), (page) => page.press("click"), (page) => page.body.add("dialog-open"), (page) => page.go("tools")]) {
    const faster = await reopened("setting", view, () => {}, null, act);
    assert.deepEqual([faster.settings, faster.restored.length], [0, 0]);  // Nothing is drawn again over what somebody does there.
    const during = (page) => page.set({ loadSettings: async () => { act(page); } });
    assert.equal((await reopened("setting", view, () => {}, null, during)).restored.length, 0);
  }
  assert.equal((await reopened("setting", view, (page) => page.go("logs"))).restored.length, 0);
});

test("only a main page is opened again", async () => {
  for (const [from, to] of [["branch", "tools"], ["setting", "setting"], ["elsewhere", ""]]) {
    const { state, open } = tab();
    const page = open();
    page.go(from);
    state.server = NEW;
    await page.poll();
    assert.equal(open().version.page(), to);
  }
});

test("the page loads it before anything asks the server, and starts where it was", () => {
  const html = read("index.html");
  assert.match(read("js/shared/ui/navigation.js"), /CarrotAppVersion\?\.restore\(\);\n  return startPage;/);
  assert.ok(html.indexOf("/js/shared/app_version.js") < html.indexOf("/js/shared/api.js"));
  assert.match(read("js/shared/ui/navigation.js"), /window\.CarrotAppVersion\?\.page\(\)\s*\|\| \(typeof window\.getWebStartPage/);
  for (const language of ["ko", "en", "zh"]) assert.match(read(`js/translations/${language}.js`), /^ {4}app_updated: "/m);
});
