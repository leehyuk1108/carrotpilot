import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");
const repo = (path) => readFileSync(new URL(`../../../../../${path}`, import.meta.url), "utf8");

function strings(language) {
  const context = { window: { CarrotTranslations: { packs: {}, register(name, pack) { this.packs[name] = pack; } } } };
  context.globalThis = context;
  vm.runInNewContext(read(`js/translations/${language}.js`), context);
  return context.window.CarrotTranslations.packs[language]?.strings || context.window.CarrotTranslations.packs[language];
}

function node() {
  const element = { textContent: "", hidden: false, disabled: false, dataset: {}, children: [], attributes: {},
    append(...items) { this.children.push(...items); }, replaceChildren(...items) { this.children = items; },
    setAttribute(name, value) { this.attributes[name] = value; } };
  element.all = () => [element, ...element.children.flatMap((child) => child.all())];
  element.words = () => element.all().map((item) => item.textContent).filter(Boolean).join("\n");
  return element;
}

function page({ replies = [], accept = true, language = "ko" } = {}) {
  const words = strings(language);
  const elements = new Map();
  const element = (id) => { if (!elements.has(id)) elements.set(id, node()); return elements.get(id); };
  const log = { posts: [], gets: [], timers: [], confirms: [], toasts: [], copies: [], selected: [], story: null };
  const kept = new Map();
  const context = vm.createContext({
    CURRENT_PAGE: "tools", LANG: language, console,
    window: { addEventListener() {}, getSelection: () => ({ selectAllChildren: (item) => log.selected.push(item) }) },
    document: { hidden: false, addEventListener() {}, getElementById: element, createElement: () => node() },
    getUIText: (key, fallback = "", vars = null) => Object.entries(vars || {}).reduce((out, [k, v]) => out.replaceAll(`{${k}}`, String(v)), words[key] ?? fallback),
    setTimeout: (fn, ms) => { log.timers.push([fn, ms]); return log.timers.length; }, clearTimeout() {},
    copyToClipboard: async (text) => { log.copies.push(text); return !log.noCopy; },
    getJson: async (url) => { log.gets.push(url); if (url.endsWith("/log")) { await log.slow; return { ok: true, log: log.story }; } const reply = replies.shift() ?? log.last; log.last = reply; if (reply instanceof Error) throw reply; return reply; },
    requestJson: async (url, options) => { log.posts.push(JSON.parse(options.body)); if (log.refuse) throw log.refuse; return { ok: true }; },
    localStorage: { getItem: (key) => kept.get(key) ?? null, setItem: (key, value) => kept.set(key, value), removeItem: (key) => kept.delete(key) },
    showAppToast: (message) => log.toasts.push(message),
    appConfirm: async (message, options) => { log.confirms.push([message, options]); return accept; },
  });
  vm.runInContext(read("js/pages/jetson_setup.js"), context);
  const settle = async () => { for (let i = 0; i < 20; i++) await null; };
  const refresh = async () => { await context.refreshJetsonSetup(); await settle(); };  // The log comes a moment after it.
  return { context, element, log, words, settle, refresh };
}

const image = { version: "20261223", download: 6.1e9, smallest: 3e10 };
const disk = { name: "sdg", vendor: "Samsung", model: "SSD 980", size: 1000204886016, speed: "5000", read_only: false, busy: false, token: "a".repeat(32),
  contents: { table: "gpt", jetson: false, partitions: [{ name: "Photos", type: "x", size: 1e12 }] } };
const look = { image, car_off: true, network: "wifi", disks: [disk] };
const idle = { ok: true, csrf: "token", disk: null, update: null, paired: false, seen: null };

test("the section sits in Tools with its own script and style", () => {
  const html = read("index.html");
  for (const part of ['id="jetsonSetup"', 'id="btnJetsonDisk"', 'id="btnJetsonUpdate"', '/js/pages/jetson_setup.js', '/css/pages/jetson_setup.css']) assert.ok(html.includes(part), part);
  assert.ok(html.indexOf("/js/generated/tools.js") > html.indexOf("/js/pages/jetson_setup.js"));
});

test("every code the comma can report has words in every language", () => {
  const codes = (file, name) => [...repo(file).matchAll(new RegExp(`${name}\\('([a-z-]+)'`, "g"))].map((m) => m[1].replaceAll("-", "_"));
  const disks = [...codes("tools/jetlink/jetson_disk.py", "DiskError"), "busy", "open", "unexpected", "stopped"];
  const updates = [...codes("tools/jetlink/jetson_release.py", "UpdateError"), "unexpected", "stopped"];
  assert.ok(disks.length > 12 && updates.length > 8);
  for (const language of ["ko", "en", "zh"]) {
    const words = strings(language);
    for (const code of disks) assert.ok(words[`jetson_disk_error_${code}`], `${language} disk ${code}`);
    for (const code of updates) assert.ok(words[`jetson_update_error_${code}`], `${language} update ${code}`);
    for (const stage of ["check", "firmware", "resume", "write", "verify", "setup", "finish"]) assert.ok(words[`jetson_disk_stage_${stage}`]);
    for (const reason of ["car", "programs", "offline", "mobile", "metered", "server"]) assert.ok(words[`jetson_disk_wait_${reason}`]);
    for (const reason of ["offline", "server", "space", "disk"]) assert.ok(words[`jetson_image_wait_${reason}`]);
    for (const code of ["image", "running", "unexpected"]) assert.ok(words[`jetson_image_error_${code}`]);
    for (const code of ["platform", "protected", "policy", "wiring", "wiring_unconfirmed", "unconfirmed"]) assert.ok(words[`jetson_update_blocked_${code}`]);
  }
  const used = [...read("js/pages/jetson_setup.js").matchAll(/(?:text|jetsonSetupText)\("([a-z_]+)"/g)].map((m) => `jetson_${m[1]}`);
  const ko = strings("ko");
  for (const key of used) assert.ok(ko[key], key);
});

test("a disk is only offered when the comma could really use it", () => {
  const { context } = page({ replies: [idle] });
  const reason = (entry, around) => context.jetsonDiskObstacle({ ...disk, ...entry }, { ...look, ...around });
  assert.equal(reason({}, {}), "");
  assert.equal(reason({}, { network: "metered" }), "");
  assert.equal(reason({}, { image: null }), "image");
  assert.equal(reason({}, { car_off: false }), "car");
  assert.equal(reason({}, { car_off: false, parked: true }), "");
  assert.equal(reason({}, { network: "mobile" }), "");
  assert.equal(reason({}, { network: "none" }), "offline");
  assert.equal(reason({}, { network: "none", image: { ...image, stored: true } }), "");
  assert.equal(reason({ busy: true }, {}), "busy");
  assert.equal(reason({ read_only: true }, {}), "read-only");
  assert.equal(reason({ size: 1e10 }, {}), "small");
  assert.equal(reason({ token: undefined, error: "open" }, {}), "open");
});

test("an SSD that was not finished says so and is not called empty", () => {
  for (const language of ["ko", "en", "zh"]) {
    const { context, words } = page({ replies: [idle], language });
    const holds = (contents) => context.jetsonDiskHolds({ ...disk, contents: { table: "none", jetson: false, partitions: [], ...contents } });
    assert.equal(holds({}), words.jetson_disk_holds_nothing);
    assert.equal(holds({ unfinished: true, resumes: true }), words.jetson_disk_holds_unfinished);
    assert.equal(holds({ unfinished: true, resumes: false }), words.jetson_disk_holds_unfinished_old);
    assert.equal(new Set([holds({}), holds({ unfinished: true, resumes: true }), holds({ unfinished: true })]).size, 3);
    assert.ok(words.jetson_disk_error_cut);
  }
});

test("what the last Jetson said about its boot firmware is on the card of its SSD", () => {
  for (const language of ["ko", "en", "zh"]) {
    const { context, words } = page({ replies: [idle], language });
    const board = (firmware, jetson = true) => context.jetsonDiskBoard({ ...disk, contents: { ...disk.contents, jetson, ...(firmware === undefined ? {} : { firmware }) } });
    const last = (state, version, rest) => ({ last: { state, reason: "", firmware: version, board: "3767-0005", target: "", ...rest }, earlier: [] });
    assert.equal(board(undefined), "");                       // A comma with an older version
    assert.equal(board(null, false), "");
    assert.equal(board(null), words.jetson_board_none);
    assert.equal(board({ last: null, earlier: [] }), words.jetson_board_never);
    assert.match(board(last("ready", "36.4.3")), /36\.4\.3/);
    const step = (firmware, target, rest) => ({ state: "updating", board: "3767-0005", firmware, target, ...rest });
    const after = (...earlier) => board({ ...last("ready", "36.4.3", { try: "1" }), earlier });
    const raised = after(step("35.5.0", "36.4.3"), step("35.3.1", "35.5.0"), step("35.3.1", "35.5.0"));
    assert.equal(raised, words.jetson_board_updated.replace("{version}", "36.4.3"));  // Not from which one: that step may be of another board.
    assert.equal(after({ state: "ready", firmware: "36.4.3", board: "3767-0005", try: "1" }, step("35.5.0", "36.4.3")), raised);
    // The updates of another board, and one that never came to its end
    const plain = board(last("ready", "36.4.3"));
    assert.equal(board({ ...last("ready", "36.4.3", { try: "0" }), earlier: [step("35.5.0", "36.4.3")] }), plain);  // This one had it from the start.
    for (const earlier of [[step("35.5.0", "36.4.3", { board: "3767-0000" })], [step("35.3.1", "35.5.0")], []]) {
      assert.equal(after(...earlier), plain);
    }
    assert.equal(board({ ...last("ready", "36.5.0", { try: "1" }), earlier: [step("35.5.0", "36.4.3")] }), board(last("ready", "36.5.0")));
    assert.match(board(last("updating", "35.3.1", { target: "35.5.0" })), /35\.3\.1.*35\.5\.0/);
    for (const reason of ["version-other", "board-other", "not-allowed", "gave-up", "file", "disk", "setting", "board-unknown", "carrier-other", "other-disk", "other-update"]) {
      const shown = board(last("refused", "35.3.1", { reason }));
      assert.ok(shown.includes("35.3.1") && !shown.includes("{") && shown.endsWith(words[`jetson_board_error_${reason.replaceAll("-", "_")}`].replace("{board}", "3767-0005")), shown);
    }
    assert.equal(board(last("refused", "0.0.0", { reason: "version-unknown" })), words.jetson_board_error_version_unknown);
    // Three updates that worked, and each time the board went back
    const back = (item) => board({ ...last("refused", "35.5.0", { reason: "gave-up" }), earlier: [{ state: "ready", firmware: "36.4.3", board: "3767-0005", try: "3", ...item }, step("35.5.0", "36.4.3")] });
    assert.ok(back({}).endsWith(words.jetson_board_error_went_back));
    const step36 = step("35.5.0", "36.4.3");
    const ready = { state: "ready", firmware: "36.4.3", board: "3767-0005", try: "1" };
    // Another board of the same kind was updated by this SSD, and this one never was
    assert.ok(board({ ...last("refused", "35.5.0", { reason: "gave-up" }), earlier: [step36, step36, step36, ready] }).endsWith(words.jetson_board_error_gave_up));
    for (const other of [{ try: "0" }, { board: "3767-0000" }, { state: "updating", target: "36.4.3" }]) assert.ok(back(other).endsWith(words.jetson_board_error_gave_up));
    for (const text of [words.jetson_board_none, words.jetson_board_never, raised]) assert.match(text, /QSPI/);
  }
});

test("a job from before the comma was off is told, and only one place says whether the SSD continues", async () => {
  const last = { state: "error", code: "cut", disk: { vendor: "Samsung", model: "SSD 980", size: disk.size }, version: image.version };
  const none = { table: "none", jetson: false, partitions: [] };
  const shown = async (disks, version = image.version) => {
    const answer = { ...idle, disk: { ...last, version }, look: { ...look, disks } };
    const { context, element, settle } = page({ replies: [{ ...idle, disk: { ...last, version } }, answer] });
    await settle();
    context.toggleJetsonDisk();
    await settle();
    const panel = element("jetsonDiskPanel");
    assert.match(panel.words(), /끝나기 전에 멈췄어요/);
    for (const button of panel.all().filter((item) => item.textContent === "젯슨 SSD로 만들기")) assert.equal(button.disabled, false);
    return panel.words();
  };
  const goesOn = /하던 데서 이어서/g;
  let words = await shown([{ ...disk, contents: { ...none, unfinished: true, resumes: true } }]);
  assert.equal(words.match(goesOn).length, 1);
  assert.match(words, /만들다 멈춘 SSD예요/);
  words = await shown([{ ...disk, contents: { ...none, unfinished: true, resumes: false } }], "older");
  assert.doesNotMatch(words, goesOn);
  assert.match(words, /처음부터/);
  // Not plugged in, or another one is: which SSD it was. Nobody knows here whether that one continues.
  for (const disks of [[], [{ ...disk, contents: none }], [{ ...disk, model: "Other", contents: { ...none, unfinished: true, resumes: false } }]]) {
    words = await shown(disks);
    assert.match(words, /만들던 SSD: Samsung SSD 980 · 1\.0 TB/);
    assert.doesNotMatch(words, goesOn);
  }
  assert.match(await shown([{ ...disk, contents: none }]), /자료가 남아 있을 수 있어요/);
});

test("making a disk asks first, names it, and sends the exact disk that was shown", async () => {
  const { context, element, log, settle } = page({ replies: [idle, { ...idle, look }] });
  await settle();
  context.toggleJetsonDisk();
  await settle();
  assert.equal(log.gets.at(-1), "/api/jetson/setup?look=1");
  const panel = element("jetsonDiskPanel");
  assert.match(panel.words(), /Samsung SSD 980 · 1\.0 TB/);
  assert.match(panel.words(), /Photos/);
  const button = panel.all().find((item) => item.textContent === "젯슨 SSD로 만들기");
  assert.equal(button.disabled, false);
  await button.onclick();
  assert.match(log.confirms[0][0], /Samsung SSD 980\(1\.0 TB\).*지워지고 되돌릴 수 없어요/);
  assert.match(log.confirms[0][0], /6\.1 GB/);
  assert.deepEqual(log.posts, [{ action: "disk-start", confirmed: true, disk: "sdg", token: "a".repeat(32), version: image.version }]);
});

test("nothing is sent when the owner says no, and a metered network is spelled out", async () => {
  const no = page({ replies: [idle, { ...idle, look }], accept: false });
  await no.settle();
  no.context.toggleJetsonDisk();
  await no.settle();
  await no.context.startJetsonDisk(disk);
  assert.deepEqual(no.log.posts, []);
  const yes = page({ replies: [idle, { ...idle, look: { ...look, network: "metered" } }] });
  await yes.settle();
  yes.context.toggleJetsonDisk();
  await yes.settle();
  await yes.context.startJetsonDisk(disk);
  assert.match(yes.log.confirms[0][0], /핫스팟/);
  assert.equal(yes.log.posts[0].metered, true);
});

test("LTE and a car in P are allowed after one popup that says what they cost", async () => {
  const start = async (around) => {
    const shown = page({ replies: [idle, { ...idle, look: { ...look, ...around } }] });
    await shown.settle();
    shown.context.toggleJetsonDisk();
    await shown.settle();
    const button = shown.element("jetsonDiskPanel").all().find((item) => item.textContent === "젯슨 SSD로 만들기");
    assert.equal(button.disabled, false);
    await button.onclick();
    assert.equal(shown.log.confirms.length, 1);
    const { action, confirmed, disk: name, token, version, ...agreed } = shown.log.posts[0];
    return [shown.log.confirms[0][0], agreed];
  };
  const [plain, nothing] = await start({ parked: false });
  assert.doesNotMatch(plain, /LTE|P단/);
  assert.deepEqual(nothing, {});
  const [mobile, lte] = await start({ network: "mobile" });
  assert.match(mobile, /지워지고[^]*6\.1 GB[^]*LTE나 휴대폰 핫스팟 데이터를/);
  assert.doesNotMatch(mobile, /P단/);
  assert.deepEqual(lte, { mobile: true });
  const [stopped, both] = await start({ network: "mobile", car_off: false, parked: true });
  assert.match(stopped, /LTE나 휴대폰 핫스팟 데이터를[^]*주행 모델, 카메라, 녹화[^]*P단에서 벗어나면/);
  assert.deepEqual(both, { mobile: true, in_p: true });
});

test("with the image already here the firmware files still come over LTE or a hotspot, and the popup says so", async () => {
  const start = async (network, firmware) => {
    const here = { ...image, stored: true, firmware };
    const shown = page({ replies: [idle, { ...idle, look: { ...look, network, image: here } }] });
    await shown.settle();
    shown.context.toggleJetsonDisk();
    await shown.settle();
    await shown.element("jetsonDiskPanel").all().find((item) => item.textContent === "젯슨 SSD로 만들기").onclick();
    const { action, confirmed, disk: name, token, version, ...agreed } = shown.log.posts[0];
    return [shown.log.confirms[0][0], agreed];
  };
  const [lte, mobile] = await start("mobile", 124317714);
  assert.match(lte, /약 124 MB를 내려받아요[^]*LTE나 휴대폰 핫스팟 데이터를 그만큼 써요/);
  assert.doesNotMatch(lte, /한 시간/);
  assert.deepEqual(mobile, {});  // no yes to the image
  const [hotspot, metered] = await start("metered", 124317714);
  assert.match(hotspot, /약 124 MB를 내려받아요[^]*핫스팟/);
  assert.deepEqual(metered, {});
  for (const network of ["mobile", "metered", "none"]) {
    const [plain, nothing] = await start(network, 0);
    assert.doesNotMatch(plain, /내려받아요|LTE|핫스팟/);
    assert.deepEqual(nothing, {});
  }
});

test("a job in P asks to stay in P", async () => {
  const job = { state: "running", stage: "write", done: 1, total: 2, disk: { model: "SSD 980", size: 1e12 } };
  for (const in_p of [true, false]) {
    const { context, element, settle } = page({ replies: [{ ...idle, disk: { ...job, in_p } }] });
    await settle();
    context.toggleJetsonDisk();
    await settle();
    assert.equal(/P단에 두고/.test(element("jetsonDiskPanel").words()), in_p);
  }
});

test("a running job shows its progress, is polled quickly, and never looks at the disk", async () => {
  const job = { state: "running", stage: "write", done: 3e9, total: 12e9, rate: 1e7, disk: { vendor: "Samsung", model: "SSD 980", size: 1e12 }, updated: 5, pid: 9 };
  const { context, element, log, settle } = page({ replies: [{ ...idle, disk: job }] });
  await settle();
  assert.match(element("jetsonDiskSub").textContent, /받아서 쓰는 중 · 25%/);
  assert.equal(log.timers.at(-1)[1], 2000);
  context.toggleJetsonDisk();
  await settle();
  assert.match(element("jetsonDiskPanel").words(), /3\.0 GB \/ 12\.0 GB · 10 MB\/s · 약 15분 남음/);
  const paused = context.jetsonDiskView({ disk: { ...job, state: "paused", reason: "car" } }, null, null);
  assert.equal(paused.title, "시동이 켜져 있어 기다리는 중");
  assert.doesNotMatch(paused.amount, /남음|\/s/);
});

test("the end of a job tells what to do next, and a failure says why", async () => {
  const { context, element, settle } = page({ replies: [{ ...idle, disk: { state: "done", stage: "finish", disk: { model: "SSD 980", size: 1e12 } }, look: { ...look, disks: [] } }] });
  await settle();
  context.toggleJetsonDisk();
  await settle();
  assert.match(element("jetsonDiskPanel").words(), /젯슨에 끼워 주세요/);
  assert.match(context.jetsonDiskView({ disk: { state: "error", code: "lost" } }, null, null).title, /^SSD 연결이 끊겼어요\. 케이블을 확인하고 다시 꽂아 주세요\. .*USB 전원/);
  assert.equal(context.jetsonDiskView({ disk: { state: "error", code: "cut" } }, null, null).title, "끝나기 전에 멈췄어요. 만드는 중에 콤마가 꺼졌을 수 있어요");
  assert.match(context.jetsonDiskView({ disk: { state: "error", code: "unexpected", detail: "OSError: x" } }, null, null).title, /알 수 없는 문제가 생겼어요 \(OSError: x\)/);
  assert.match(context.jetsonDiskView({ disk: { state: "error", code: "brand-new", detail: "why" } }, null, null).title, /알 수 없는 문제가 생겼어요 \(why\)/);
});

test("the update row checks once by itself and offers only a real difference", async () => {
  const seen = { fresh: true, needed: true, blockers: [], model: "NVIDIA Jetson Orin NX Engineering Reference Developer Kit" };
  const { context, element, log, settle } = page({ replies: [{ ...idle, paired: true }, { ...idle, paired: true, seen }] });
  await settle();
  assert.deepEqual(log.posts, [{ action: "update-check", confirmed: true, auto: true }]);  // It keeps no Jetson awake.
  assert.equal(element("btnJetsonUpdate").hidden, false);
  assert.equal(element("jetsonUpdateLabel").textContent, "젯슨 새 버전이 있어요");
  assert.equal(element("jetsonUpdateSub").textContent, "Jetson Orin NX");
  assert.equal(element("jetsonUpdateAction").textContent, "받기");
  await context.pressJetsonUpdate();
  assert.equal(log.posts.at(-1).action, "update-start");
  const view = (value, failure = null) => context.jetsonUpdateView({ ...idle, paired: true, ...value }, "", failure);
  assert.equal(view({ seen: { ...seen, needed: false } }).kind, "current");
  assert.equal(view({ seen: { ...seen, fresh: false } }).kind, "unknown");
  assert.equal(view({ seen: { ...seen, blockers: ["wiring-unconfirmed"] } }).sub, "젯슨이 연결 방식을 확인하는 중이에요. 몇 분 뒤 다시 해 주세요");
  assert.equal(view({ update: { state: "running", stage: "send" } }).kind, "job");
  assert.equal(view({}, { code: "connection" }).sub, "젯슨이 연결되어 있지 않아요");
  assert.equal(view({ update: { state: "error", code: "unconfirmed" } }).kind, "error");
  assert.equal(view({ update: { state: "error", code: "unconfirmed" }, seen: { ...seen, needed: false } }).kind, "current");
});

test("a sleeping Jetson is not woken just to look for an update", async () => {
  const { context, element, log, settle } = page({ replies: [{ ...idle, paired: true, asleep: true }] });
  await settle();
  assert.deepEqual(log.posts, []);
  assert.equal(element("btnJetsonUpdate").hidden, false);
  await context.pressJetsonUpdate();
  assert.deepEqual(log.posts, [{ action: "update-check", confirmed: true }]);
});

test("the question before an update says what happens to a sleeping Jetson", async () => {
  for (const asleep of [false, true]) {
    const { context, log, settle, words } = page({ replies: [{ ...idle, paired: true, asleep, seen: { fresh: true, needed: true, blockers: [], model: "Orin NX" } }] });
    await settle();
    let asked = "";
    context.appConfirm = async (question) => { asked = question; return true; };
    await context.pressJetsonUpdate();
    assert.equal(log.posts.at(-1).action, "update-start");
    assert.equal(asked, words.jetson_update_confirm + (asleep ? `\n\n${words.jetson_model_asleep_work}` : ""));
  }
});

test("a comma that never had a Jetson or its files offers to make the SSD", async () => {
  const { element, log, words, settle, context } = page({ replies: [{ ...idle, image: { state: "none", version: "1", done: 0, total: 3.7e9, stored: 0 } }] });
  await settle();
  assert.doesNotMatch(read("index.html").match(/<section id="jetsonSetup"[^>]*>/)[0], /hidden/);
  assert.equal(element("btnJetsonUpdate").hidden, true);
  assert.equal(element("jetsonDiskLabel").textContent, words.jetson_disk_title);
  assert.equal(element("jetsonDiskSub").textContent, words.jetson_disk_sub);
  assert.deepEqual(log.posts, []);
  context.toggleJetsonDisk();
  await settle();
  assert.ok(element("jetsonDiskPanel").words().includes(words.jetson_image_get));
});

test("a page that gets no answer keeps the section and says why", async () => {
  const cases = [["address", 403], ["restart", 404], ["answer", 503], ["answer", undefined]];
  for (const [reason, status] of cases) {
    const { context, element, log, words, settle } = page({ replies: [Object.assign(new Error("no"), { status })] });
    await settle();
    assert.equal(element("jetsonSetup").hidden, false, reason);
    assert.equal(element("btnJetsonUpdate").hidden, true, reason);
    assert.equal(element("jetsonDiskSub").textContent, words[`jetson_blocked_${reason}`], reason);
    context.toggleJetsonDisk();
    await settle();
    assert.equal(element("jetsonDiskPanel").words(), words[`jetson_blocked_${reason}_help`], reason);
    assert.equal(log.timers.length > 0, status !== 403, reason);  // Another address needs another page. The rest can pass.
    assert.deepEqual(log.posts, []);
  }
  for (const language of ["ko", "en", "zh"]) {
    for (const [reason] of cases) assert.ok(strings(language)[`jetson_blocked_${reason}`] && strings(language)[`jetson_blocked_${reason}_help`], `${language} ${reason}`);
  }
});

test("a comma that answers again shows its rows again, and one lost answer changes nothing", async () => {
  const gone = Object.assign(new Error("no"), { status: 404 });
  const { element, log, words, settle } = page({ replies: [gone, { ...idle, paired: true, seen: { fresh: true, needed: false } }, new Error("offline"), idle] });
  await settle();
  assert.equal(element("jetsonDiskSub").textContent, words.jetson_blocked_restart);
  log.timers.at(-1)[0]();
  await settle();
  assert.equal(element("btnJetsonUpdate").hidden, false);
  assert.equal(element("jetsonDiskSub").textContent, words.jetson_disk_sub);
  log.timers.at(-1)[0]();
  await settle();
  assert.equal(element("btnJetsonUpdate").hidden, false);
  assert.equal(element("jetsonDiskSub").textContent, words.jetson_disk_sub);
});

const getting = { state: "running", version: "1", done: 1.5e9, total: 3.7e9, rate: 8e5, reason: null };

test("the files can be downloaded ahead, after one popup that names LTE and the drive recordings", async () => {
  const none = { ...getting, state: "none", done: 0, rate: null, firmware: 1.2e8 };
  const { context, element, log, settle } = page({ replies: [{ ...idle, image: none }, { ...idle, image: none, look: { ...look, disks: [] } }, { ...idle, image: getting, look: { ...look, disks: [] } }] });
  await settle();
  context.toggleJetsonDisk();
  await settle();
  const button = (words) => element("jetsonDiskPanel").all().find((item) => item.onclick && item.textContent === words);
  assert.match(element("jetsonDiskPanel").words(), /3\.7 GB/);
  await button("파일 미리 받기").onclick();
  await settle();
  assert.match(log.confirms[0][0], /3\.7 GB[^]*주행 중에도[^]*핫스팟으로[^]*120 MB[^]*이어서 받아요[^]*오래된 주행 녹화부터/);
  assert.deepEqual(log.posts, [{ action: "image-get", confirmed: true, version: "1" }]);
  assert.match(element("jetsonDiskSub").textContent, /파일을 미리 받는 중 · 40%/);
  assert.match(element("jetsonDiskPanel").words(), /1\.5 GB \/ 3\.7 GB · 1 MB\/s · 약 46분 남음/);
  assert.equal(log.timers.at(-1)[1], 2000);
  await button("멈추기").onclick();
  assert.equal(log.confirms.length, 1);
  assert.equal(log.posts.at(-1).action, "image-stop");
});

test("a finished download asks for the SSD, once, and then needs no network", async () => {
  const done = { state: "done", version: "1", done: 3.7e9, total: 3.7e9, stored: 3.7e9 };
  const { context, element, log, settle } = page({ replies: [{ ...idle, image: getting }, { ...idle, image: done, look: { ...look, network: "none", image: { ...image, stored: true } } }] });
  await settle();
  assert.deepEqual(log.toasts, []);
  context.toggleJetsonDisk();
  await settle();
  await context.refreshJetsonSetup();
  assert.deepEqual(log.toasts, ["젯슨 SSD 파일을 다 받았어요. 콤마에 SSD를 꽂아 주세요"]);
  assert.equal(element("jetsonDiskSub").textContent, "파일을 다 받았어요. SSD를 꽂아 주세요");
  await element("jetsonDiskPanel").all().find((item) => item.textContent === "젯슨 SSD로 만들기").onclick();
  assert.doesNotMatch(log.confirms[0][0], /내려받아요|LTE|핫스팟/);
  assert.deepEqual(log.posts, [{ action: "disk-start", confirmed: true, disk: "sdg", token: "a".repeat(32), version: image.version }]);
  await element("jetsonDiskPanel").all().find((item) => item.textContent === "받은 파일 지우기 (3.7 GB)").onclick();
  assert.equal(log.posts.at(-1).action, "image-delete");
});

test("what is still on its way for a new board can be stopped, and holds up nothing", async () => {
  const done = { state: "done", version: "1", done: 3.7e9, total: 3.7e9, stored: 3.7e9, firmware: 1.2e8, getting: true };
  const { context, element, log, settle } = page({ replies: [{ ...idle, image: done, look: { ...look, image: { ...image, stored: true } } }] });
  await settle();
  context.toggleJetsonDisk();
  await settle();
  const button = (words) => element("jetsonDiskPanel").all().find((item) => item.onclick && item.textContent === words);
  assert.ok(element("jetsonDiskPanel").words().includes(strings("ko").jetson_image_firmware));
  assert.ok(button("젯슨 SSD로 만들기") && button("받은 파일 지우기 (3.7 GB)"));
  await button("멈추기").onclick();
  assert.equal(log.posts.at(-1).action, "image-stop");
  for (const getting of [false, undefined, 1]) {
    const other = page({ replies: [{ ...idle, image: { ...done, getting }, look }] });
    await other.settle();
    other.context.toggleJetsonDisk();
    await other.settle();
    assert.ok(!other.element("jetsonDiskPanel").words().includes(strings("ko").jetson_image_firmware));
  }
});

test("the files can still be stopped and deleted after an SSD job ended", async () => {
  const done = { state: "done", version: "1", done: 3.7e9, total: 3.7e9, stored: 3.7e9 };
  for (const state of ["done", "error", "cancelled"]) {
    const disk = { state, code: "drove", stage: "write", disk: { vendor: "Samsung", model: "SSD 980", size: 1e12 } };
    for (const [files, words] of [[getting, "멈추기"], [done, "받은 파일 지우기 (3.7 GB)"]]) {
      const { context, element, settle } = page({ replies: [{ ...idle, disk, image: files, look }] });
      await settle();
      context.toggleJetsonDisk();
      await settle();
      assert.ok(element("jetsonDiskPanel").all().find((item) => item.onclick && item.textContent === words), `${state}: ${words}`);
      assert.equal(/꽂아 주세요/.test(element("jetsonDiskPanel").all().find((item) => item.className === "jetson-setup__disk")?.words() || ""), files === done && state !== "done");
    }
  }
});

test("files of an older version count for nothing but can be deleted", async () => {
  const old = { state: "none", version: "2", done: 0, total: 3.7e9, stored: 3.8e9 };
  const { context, element, log, settle } = page({ replies: [{ ...idle, image: old, look: { ...look, network: "mobile", image: { ...image, download: 3.7e9 } } }] });
  await settle();
  context.toggleJetsonDisk();
  await settle();
  const button = (words) => element("jetsonDiskPanel").all().find((item) => item.onclick && item.textContent === words);
  assert.match(element("jetsonDiskPanel").words(), /새 버전으로 바뀌었어요/);
  assert.ok(button("받은 파일 지우기 (3.8 GB)"));
  await button("파일 미리 받기").onclick();
  await settle();
  await button("젯슨 SSD로 만들기").onclick();
  assert.match(log.confirms[0][0], /약 3\.7 GB/);
  assert.match(log.confirms[1][0], /약 3\.7 GB/);
});

test("other pages look only while a download runs, and a paused or refused one says why", async () => {
  const away = page({ replies: [idle, { ...idle, image: getting }] });
  await away.settle();
  away.context.CURRENT_PAGE = "home";
  const timers = away.log.timers.length;
  await away.context.refreshJetsonSetup();                      // nothing was asked for: no look at all
  assert.deepEqual([away.log.gets.length, away.log.timers.length], [1, timers]);
  vm.runInContext("jetsonSetup.value = { image: { state: 'running' } }", away.context);
  await away.context.refreshJetsonSetup();
  assert.equal(away.log.gets.length, 2);
  assert.equal(away.log.timers.at(-1)[1], 60000);
  const view = (image, failure = null) => away.context.jetsonImageView({ image }, failure);
  assert.equal(view({ ...getting, state: "paused", reason: "offline" }).title, "인터넷을 기다리는 중");
  assert.equal(view({ ...getting, state: "error", reason: "image" }).title, "이 버전에는 젯슨 SSD 파일이 아직 없어요");
  assert.equal(view({ ...getting, state: "none" }, { code: "version" }).kind, "error");
});

test("a job that ended with an error shows what happened, step by step", async () => {
  const job = { state: "error", code: "lost", log: "100-7", disk: { vendor: "Samsung", model: "SSD 980", size: disk.size }, version: image.version };
  const story = { name: "100-7", at: 1766600000, commit: "abcdef01", open: false, lines: [
    { t: 0, event: "start", disk: { ...job.disk, speed: "480", usb: "174c:2362" }, in_p: true, version: image.version }, { t: 5, event: "stage", stage: "write", total: 1e10 },
    { t: 60, event: "progress", stage: "write", done: 4.2e9, total: 1e10, rate: 3e6 }, { t: 61, event: "wait", reason: "offline" }, { t: 181, event: "go", waited: 120 },
    { t: 190, event: "retry", detail: "OSError: no" }, { t: 200, event: "kernel", text: "usb 4-1: USB disconnect" }, { t: 201, event: "brand-new" }, { t: 201, event: "less" },
    { t: 202, event: "error", code: "lost", detail: "[Errno 5]", stage: "write", done: 4.2e9, total: 1e10, where: "jetson_disk.py:1 x" }] };
  const { context, element, log, settle, refresh } = page({ replies: [{ ...idle, disk: job, look }] });
  log.story = story;
  await settle();
  assert.ok(!log.gets.some((url) => url.endsWith("/log")));  // Only for someone who opened it
  vm.runInContext("jetsonSetup.open = true", context);
  await refresh();
  await refresh();
  assert.equal(log.gets.filter((url) => url.endsWith("/log")).length, 1);
  const panel = element("jetsonDiskPanel");
  const words = panel.words();
  for (const part of ["멈추기까지의 기록", "USB 480 Mbps", "P단", "받아서 쓰는 중 · 42% · 3 MB/s", "인터넷을 기다리는 중", "2분 기다린 뒤 다시 진행", "OSError: no", "usb 4-1: USB disconnect",
    "brand-new", "같은 일이 너무 자주", "오류: lost · [Errno 5] · 받아서 쓰는 중 42% · jetson_disk.py:1 x"]) assert.ok(words.includes(part), part);
  await panel.all().find((item) => item.textContent === "기록 복사").onclick();
  await settle();
  assert.deepEqual([log.toasts, log.selected], [["기록을 복사했어요"], []]);
  assert.match(log.copies[0], /^멈추기까지의 기록 · 2025-12-2\d · abcdef01\nSSD 연결이 끊겼어요.*\n\d\d:\d\d:\d\d 시작/);
  assert.equal(log.copies[0].split("\n").length, 2 + story.lines.length);
  for (const [line, expected] of [[{ event: "stopped", why: "low_voltage" }, /전압이 낮아서/], [{ event: "stopped", why: "DoReboot" }, /재부팅/], [{ event: "stopped", why: null }, /^멈췄어요$|^중지/],
    [{ event: "stopped", why: "Other" }, /Other/], [{ event: "cut" }, /전원이 갑자기 꺼진/], [{ event: "gone" }, /이유를 남기지 못하고/],
    [{ event: "gone", why: "memory" }, /메모리를 넘었어요/]]) {
    assert.match(context.jetsonLogRows({ lines: [{ t: 0, ...line }] })[0][1], expected);
  }
});

test("without a log, or while the page has another reason to tell, the page stays as it was", async () => {
  const job = { state: "error", code: "cut", disk: disk, version: image.version };
  const { context, element, log, settle, refresh } = page({ replies: [{ ...idle, disk: job, look }] });
  vm.runInContext("jetsonSetup.open = true", context);
  await refresh();
  assert.ok(!log.gets.some((url) => url.endsWith("/log")) && !element("jetsonDiskPanel").words().includes("멈추기까지의 기록"));
  log.last = { ...idle, disk: { ...job, log: "100-7" }, look };  // The file is gone.
  await refresh();
  assert.ok(!element("jetsonDiskPanel").words().includes("멈추기까지의 기록"));
  for (const language of ["ko", "en", "zh"]) {
    const words = strings(language);
    for (const why of ["low_voltage", "offroad_timeout", "doreboot", "doshutdown", "douninstall"]) assert.ok(words[`jetson_log_why_${why}`], `${language} ${why}`);
  }
});

test("the log on the page is that of the error above it", async () => {
  const job = (name, code) => ({ state: "error", code, log: name, disk, version: image.version });
  const story = (name, code, open = false) => ({ name, at: 1766600000, commit: "abcdef01", open, lines: [{ t: 0, event: "start", disk }, { t: 9, event: "error", code }] });
  const { context, element, log, settle, refresh } = page({ replies: [{ ...idle, disk: job("100-7", "lost"), look }] });
  const shown = () => element("jetsonDiskPanel").words();
  await settle();
  vm.runInContext("jetsonSetup.open = true", context);
  log.story = story("100-7", "lost");
  await refresh();
  assert.ok(shown().includes("오류: lost"));
  // The panel was closed while another job ended. Opening it draws the page before anything has been asked.
  vm.runInContext("jetsonSetup.open = false", context);
  log.last = { ...idle, disk: job("200-8", "download"), look };
  await refresh();
  vm.runInContext("jetsonSetup.open = true", context);
  context.renderJetsonSetup();
  assert.ok(!shown().includes("오류: lost") && !shown().includes("멈추기까지의 기록"));
  await refresh();  // The answer is still about the first one.
  assert.ok(!shown().includes("멈추기까지의 기록"));
  log.story = story("200-8", "download", true);  // The job still writes its last lines.
  await refresh();
  log.story = { ...story("200-8", "download"), lines: [...story("200-8", "download").lines, { t: 10, event: "kernel", text: "usb 4-1: USB disconnect" }] };
  await refresh();
  assert.ok(shown().includes("오류: download") && shown().includes("usb 4-1: USB disconnect"));
  // As many lines as before, but other ones: a long log is shown from its end.
  vm.runInContext("jetsonSetup.log.open = true", context);
  log.story = { ...log.story, open: false, lines: [...log.story.lines.slice(0, 2), { t: 11, event: "kernel", text: "usb 4-1: something else" }] };
  await refresh();
  assert.ok(shown().includes("usb 4-1: something else") && !shown().includes("USB disconnect"));
  const asked = log.gets.length;
  await refresh();
  assert.equal(log.gets.length, asked + 1);
});

test("a copy that did not work says so, and holds nothing a server said", async () => {
  const job = { state: "error", code: "unexpected", detail: "ValueError: https://demo.example/?sig=DEMO", log: "100-7", disk, version: image.version };
  const { context, element, log, settle, refresh } = page({ replies: [{ ...idle, disk: job, look }] });
  log.story = { name: "100-7", at: 1766600000, commit: "abcdef01", open: false, lines: [{ t: 0, event: "start", disk }, { t: 9, event: "error", code: "unexpected", detail: "ValueError" }] };
  log.noCopy = true;
  await settle();
  vm.runInContext("jetsonSetup.open = true", context);
  await refresh();
  await element("jetsonDiskPanel").all().find((item) => item.textContent === "기록 복사").onclick();
  await settle();
  assert.ok(!log.copies[0].includes("DEMO") && log.copies[0].includes("ValueError"));
  assert.ok(log.selected.length === 1 && log.toasts.length === 1 && log.toasts[0].startsWith("복사하지 못했어요"));
});

test("the shared copy tells whether it worked", async () => {
  const source = read("js/shared/utils.js").match(/async function copyToClipboard[\s\S]*?\n}\n/)[0];
  const run = async (secure, works) => {
    const context = vm.createContext({ window: { isSecureContext: secure },
      navigator: { clipboard: { writeText: () => works ? Promise.resolve() : Promise.reject(new Error("no")) } },
      document: { createElement: () => ({ style: {}, focus() {}, select() {} }), body: { appendChild() {}, removeChild() {} },
        execCommand: () => { if (works === null) throw new Error("no"); return works; } } });
    vm.runInContext(source, context);
    return context.copyToClipboard("x");
  };
  assert.deepEqual([await run(true, true), await run(true, false), await run(false, true), await run(false, false), await run(false, null)], [true, false, true, false, false]);
});

test("the error is shown before its log has come, and a late log never belongs to another job", async () => {
  const story = { name: "100-7", at: 1766600000, commit: "abcdef01", open: false, lines: [{ t: 0, event: "start", disk }, { t: 9, event: "error", code: "lost" }] };
  const running = { state: "running", stage: "write", done: 1, total: 100, rate: 1, disk, version: image.version };
  const { context, element, log, refresh, settle } = page({ replies: [{ ...idle, disk: running }] });
  await settle();
  vm.runInContext("jetsonSetup.open = true", context);
  let arrive;
  log.slow = new Promise((resolve) => { arrive = resolve; });
  log.story = story;
  log.last = { ...idle, disk: { ...running, state: "error", code: "lost", log: "100-7" }, look };
  await refresh();
  const words = () => element("jetsonDiskPanel").words();
  assert.ok(words().includes("SSD 연결이 끊겼어요") && !words().includes("멈추기까지의 기록"));
  await refresh();  // The page goes on, and does not ask twice for the same log.
  assert.equal(log.gets.filter((url) => url.endsWith("/log")).length, 1);
  log.last = { ...idle, disk: running };  // It was started again meanwhile.
  await refresh();
  arrive();
  await settle();
  assert.ok(!words().includes("멈추기까지의 기록") && vm.runInContext("jetsonSetup.log === null", context));
  log.last = { ...idle, disk: { ...running, state: "error", code: "lost", log: "100-7" }, look };
  await refresh();
  assert.ok(words().includes("멈추기까지의 기록"));
});
