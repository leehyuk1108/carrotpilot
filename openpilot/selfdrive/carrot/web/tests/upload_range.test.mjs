import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";
import { buildDrive, formatElapsed, minutesToSend } from "../src/features/logs/drive_timeline.js";
import { bindUploadRanges, uploadRangeInfoHtml, uploadRangesHtml } from "../src/features/logs/upload_range.js";
import { uploadProblemAt } from "../src/features/logs/upload_reason.js";
import { dashcamUploadStats } from "../src/features/logs/upload_summary.js";

const escapeHtml = (value) => String(value ?? "").replace(/[&<>"']/g, (c) => ({
  "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
}[c]));
const getUIText = (_key, fallback, vars = {}) => fallback.replace(/\{(\w+)\}/g, (_, name) => String(vars[name] ?? ""));

test("the choice shows each range with its size, and what it means follows the choice", () => {
  const ranges = [
    { id: "scene", title: "This <scene>", detail: "5 before", size: "86 MB", label: "13:35 – 13:42", notes: [] },
    { id: "drive", title: "The whole drive", detail: "1 hr 31 min", size: "1.1 GB", label: "12:10 – 13:41", notes: ["whole way", "2 left out"] },
  ];
  const html = uploadRangesHtml(ranges, "scene", { escapeHtml, getUIText });
  assert.match(html, /value="scene" checked/);
  assert.doesNotMatch(html, /value="drive" checked|This <scene>|whole way/);
  assert.match(html, /86 MB[\s\S]*1\.1 GB[\s\S]*13:35 – 13:42/);

  const inputs = ranges.map(({ id }) => ({ value: id, checked: id === "scene", addEventListener(_type, fn) { this.change = fn; } }));
  const info = { innerHTML: "" };
  const read = bindUploadRanges({ querySelector: () => info, querySelectorAll: () => inputs }, ranges, "scene", { escapeHtml });
  assert.equal(read(), "scene");
  Object.assign(inputs[0], { checked: false });
  Object.assign(inputs[1], { checked: true });
  inputs[1].change();
  assert.equal(read(), "drive");
  assert.match(info.innerHTML, /12:10 – 13:41[\s\S]*whole way[\s\S]*2 left out/);
  assert.equal(uploadRangeInfoHtml({ label: "", notes: [] }, { escapeHtml }), "");
});

// The scene and the whole drive through the real dialog path of dashcam.js, against stand-ins for the page and the comma.
const source = await readFile(new URL("../src/features/logs/dashcam.js", import.meta.url), "utf8");
const cut = (from, to) => source.slice(source.indexOf(from), source.indexOf(to));
const code = [
  source.match(/const DASHCAM_WHOLE_DRIVE_NOTE = .*\n/)[0],
  cut("// When the minutes were driven.", "// How long the browser plays a segment for."),
  cut("async function uploadDashcamSegments(", "async function uploadRecentDashcamSegments("),
].join("\n");

const driveOf = (count, epoch = 1_766_600_000) => buildDrive({
  route: "r", segments: Array.from({ length: count }, (_, index) => ({ segment: `r--${index}`, index, startEpoch: epoch + index * 60 })),
});

async function send(drive, index, { pick = null, unready = [], range, ok = true } = {}) {
  const requests = [];
  const toasts = [];
  const asked = [];
  const context = vm.createContext({
    dashcamUploadActiveJobId: null,
    getRememberedDashcamUploadJob: () => null,
    getUIText, escapeHtml, minutesToSend, formatElapsed, uploadProblemAt, uploadRangesHtml, uploadRangeInfoHtml, dashcamUploadStats,
    dayLabel: () => "Today",
    clockLabel: (epoch) => `@${epoch}`,
    lengthLabel: (seconds) => `${seconds / 60} min`,
    formatLogBytes: (bytes) => `${bytes} B`,
    showAppToast: (message) => toasts.push(message),
    openAppDialog: async () => { throw new Error("a scene must not ask which files"); },
    appConfirm: async (_message, options) => { asked.push(options.messageHtml); return ok; },
    dashcamUploadConfirmHtml: (stats) => `brief ${stats.segments}`,
    uploadReasonFormHtml: () => "reason",
    bindUploadReasonForm: (_root, at) => () => ({ at }),
    bindUploadRanges: (_root, _ranges, selected) => () => pick || selected,
    dashcamDateParts: () => null,
    document: { getElementById: () => "dialog-body" },
    postJson: async (url, body) => {
      requests.push({ url, ...body });
      const segments = body.segments.filter((name) => !unready.includes(name));
      if (url.endsWith("/summary")) {
        return { reasonSupported: true, summaries: segments.map((segment) => ({ segment, files: [{ name: "rlog.zst", size: 10 }] })) };
      }
      return { job_id: "job" };
    },
    rememberDashcamUploadJob() {},
    clearRememberedDashcamUploadJob() {},
    pollDashcamUploadJob: async () => ({ ok: true, uploaded: 1, total: 1, results: [] }),
    isDashcamUploadCanceledError: () => false,
    openDashcamUploadProgress: () => ({ update() {}, setSummary() {}, settle: async () => {}, close: async () => {} }),
    showDashcamUploadResult: async () => {},
  });
  vm.runInContext(code, context);
  const item = drive.segments[index];
  await context.sendDashcamScene({ drive, item, playedAt: 12, length: 0 }, range);
  return { requests: JSON.parse(JSON.stringify(requests)), asked: asked[0] || "", toasts };
}
const names = (from, to) => Array.from({ length: to - from + 1 }, (_, i) => `r--${from + i}`);

test("a scene goes with the five minutes before it and the one after it unless the whole drive is picked", async () => {
  const near = await send(driveOf(91), 80);
  assert.deepEqual(near.requests.map((r) => [r.url.split("/").pop(), r.segments.length, r.skipUnready]), [["summary", 91, true], ["start", 7, true]]);
  assert.deepEqual(near.requests[1].segments, names(75, 81));
  assert.deepEqual(near.requests[1].reason.at, { segment: "r--80", offset: 12, epoch: 1_766_600_000 + 80 * 60 + 12 });
  assert.match(near.asked, /7 min \(5 before, 1 after\)[\s\S]*70 B[\s\S]*91 min[\s\S]*910 B/);
  assert.match(near.asked, new RegExp(`@${1_766_600_000 + 75 * 60} – @${1_766_600_000 + 82 * 60}`));

  const whole = await send(driveOf(91), 80, { pick: "drive" });
  assert.deepEqual(whole.requests[1].segments, names(0, 90));
  assert.deepEqual(whole.requests[1].reason.at, near.requests[1].reason.at);   // the moment goes with the whole drive too
});

test("the drive menu opens the same dialog on the whole drive, and canceling sends nothing", async () => {
  const menu = await send(driveOf(20), 3, { range: "drive" });
  assert.match(menu.asked, /value="drive" checked[\s\S]*whole way you drove/);
  assert.equal(menu.requests[1].segments.length, 20);
  assert.equal((await send(driveOf(20), 3, { ok: false })).requests.length, 1);
});

test("a drive no longer than the scene's minutes offers no choice", async () => {
  const { asked, requests } = await send(driveOf(3), 1);
  assert.match(asked, /^brief 3[\s\S]*whole way you drove/);
  assert.doesNotMatch(asked, /radio/);
  assert.deepEqual(requests[1].segments, names(0, 2));
});

test("minutes without a finished log are left out and said, but never the one on screen", async () => {
  const { asked, requests, toasts } = await send(driveOf(30), 20, { pick: "drive", unready: ["r--4", "r--29"], range: "drive" });
  assert.deepEqual(requests[1].segments, names(0, 28).filter((name) => name !== "r--4"));
  assert.match(asked, /2 min that are not finished or hold no log are left out/);
  assert.deepEqual(toasts.filter((line) => /Error/.test(line)), []);
  const own = await send(driveOf(30), 29, { unready: ["r--29"] });
  assert.equal(own.requests.length, 1);
  assert.match(own.toasts[0], /not finished recording yet/);
  const rest = await send(driveOf(30), 29, { unready: ["r--29"], range: "drive" });   // the menu's "whole drive" from there
  assert.deepEqual(rest.requests[1].segments, names(0, 28));
  assert.equal(rest.requests[1].reason.at, null);
  assert.doesNotMatch(rest.asked, /radio/);
  const short = await send(driveOf(3), 2, { unready: ["r--2"], range: "drive" });
  assert.deepEqual(short.requests[1].segments, names(0, 1));
  assert.equal((await send(driveOf(3), 2, { unready: ["r--2"] })).requests.length, 1);
});
