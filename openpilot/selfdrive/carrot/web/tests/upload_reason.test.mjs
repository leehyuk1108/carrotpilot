import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";
import {
  UPLOAD_REASON_TAGS,
  bindUploadReasonForm,
  cleanUploadReasonText,
  formatProblemOffset,
  normalizeUploadReason,
  uploadProblemAt,
  uploadReasonFormHtml,
} from "../src/features/logs/upload_reason.js";
import { dashcamUploadStats } from "../src/features/logs/upload_summary.js";

const escapeHtml = (value) => String(value ?? "").replace(/[&<>"']/g, (c) => ({
  "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
}[c]));
const getUIText = (_key, fallback, vars = {}) => fallback.replace(/\{(\w+)\}/g, (_, name) => String(vars[name] ?? ""));

test("an empty note is no note, and every part is checked", () => {
  assert.equal(normalizeUploadReason({}), null);
  assert.equal(normalizeUploadReason({ tags: [], text: "  \n\t " }), null);
  assert.deepEqual(normalizeUploadReason({ tags: ["brake", "nope", "brake", "screen"], text: " 저속에서\n브레이크 " }), {
    tags: ["brake", "screen"], text: "저속에서 브레이크",
  });
  const at = { segment: "route--3", offset: 75.8, epoch: 1764841692.9 };
  assert.deepEqual(normalizeUploadReason({ includeAt: true, at }), { at: { segment: "route--3", offset: 75, epoch: 1764841692 } });
  assert.equal(normalizeUploadReason({ includeAt: false, at }), null);   // unticked: the moment stays home
  assert.equal(cleanUploadReasonText("가".repeat(500)).length, 300);
  assert.equal(cleanUploadReasonText("a\u202eb\u2028c\u0000d"), "a b c d");
  assert.equal(cleanUploadReasonText("a\u061cb\ud800c\u200dd\u2066e"), "a b c d e");   // every bidi mark, lone surrogates
  const emoji = cleanUploadReasonText("가".repeat(299) + "🚗🚗");
  assert.equal(Array.from(emoji).length, 300);
  assert.ok(emoji.endsWith("🚗"));                                                           // never half an emoji
  assert.deepEqual(UPLOAD_REASON_TAGS.map((tag) => tag.id), ["steer", "brake", "accel", "disengage", "navdy", "screen", "other"]);
});

test("the paused moment is placed in the segment like the player's subtitle", () => {
  // A 58 s clip that ends at the segment's end starts 58 s before it.
  assert.deepEqual(uploadProblemAt("route--3", 12.7, 58, { startEpoch: 1000, endEpoch: 1060 }), { segment: "route--3", offset: 12, epoch: 1014 });
  assert.deepEqual(uploadProblemAt("route--3", 12.7, NaN, { startEpoch: 1000, endEpoch: 1060 }), { segment: "route--3", offset: 12, epoch: 1012 });
  assert.deepEqual(uploadProblemAt("route--3", 5, 60, null), { segment: "route--3", offset: 5 });
  assert.equal(uploadProblemAt("", 5, 60, null), null);
  assert.equal(uploadProblemAt("route--3", NaN, 60, null), null);
  assert.equal(uploadProblemAt("route--3", -1, 60, null), null);
  assert.equal(formatProblemOffset(75), "1:15");
  assert.equal(formatProblemOffset(5), "0:05");
});

test("the form escapes its labels and offers the moment only when there is one", () => {
  const evil = (key, fallback, vars) => (key === "upload_reason_tag_brake" ? "<img src=x onerror=alert(1)>" : getUIText(key, fallback, vars));
  const html = uploadReasonFormHtml({ at: null, escapeHtml, getUIText: evil });
  assert.match(html, /&lt;img src=x onerror=alert\(1\)&gt;/);
  assert.doesNotMatch(html, /<img/);
  assert.doesNotMatch(html, /data-reason-at/);
  assert.equal((html.match(/data-reason-tag=/g) || []).length, 7);
  assert.match(html, /maxlength="300"/);
  const withAt = uploadReasonFormHtml({ at: { segment: "route--3", offset: 75, epoch: 1 }, escapeHtml, getUIText, formatClock: () => "19:48:12" });
  assert.match(withAt, /data-reason-at checked/);
  assert.match(withAt, /19:48:12 \(1:15 into the clip\)/);
});

// A small stand-in for the dialog body, enough for the form's buttons, text box and checkbox.
function fakeForm({ text = "", checked = true, withAt = true } = {}) {
  const attrs = (initial) => {
    const map = new Map(Object.entries(initial));
    return { getAttribute: (k) => (map.has(k) ? map.get(k) : null), setAttribute: (k, v) => map.set(k, String(v)) };
  };
  const tags = UPLOAD_REASON_TAGS.map((tag) => {
    const listeners = [];
    const el = {
      ...attrs({ "data-reason-tag": tag.id, "aria-pressed": "false" }),
      classList: { toggle() {} },
      addEventListener: (type, fn) => listeners.push(fn),
      click: () => listeners.forEach((fn) => fn()),
    };
    return el;
  });
  const input = { value: text };
  const box = { checked };
  const form = {
    querySelectorAll(selector) {
      if (selector === "[data-reason-tag]") return tags;
      if (selector === '[data-reason-tag][aria-pressed="true"]') return tags.filter((el) => el.getAttribute("aria-pressed") === "true");
      return [];
    },
    querySelector(selector) {
      if (selector === "[data-reason-text]") return input;
      if (selector === "[data-reason-at]") return withAt ? box : null;
      return null;
    },
  };
  return { root: { querySelector: (s) => (s === "[data-upload-reason]" ? form : null) }, tags, input, box };
}

test("the bound form reads the pressed tags, the line and the ticked moment", () => {
  const at = { segment: "route--3", offset: 12, epoch: 1014 };
  const { root, tags, input, box } = fakeForm();
  const read = bindUploadReasonForm(root, at);
  assert.deepEqual(read(), { at });
  tags[1].click();
  tags[5].click();
  tags[5].click();     // pressed twice: off again
  input.value = "저속에서 브레이크";
  assert.deepEqual(read(), { tags: ["brake"], text: "저속에서 브레이크", at });
  box.checked = false;
  assert.deepEqual(read(), { tags: ["brake"], text: "저속에서 브레이크" });
  assert.equal(bindUploadReasonForm({ querySelector: () => null }, at)(), null);
});

// The dialog path of uploadDashcamSegments, run against stand-ins like dashcam_upload_scope.test.mjs.
const source = await readFile(new URL("../src/features/logs/dashcam.js", import.meta.url), "utf8");
const uploadFunction = source.slice(source.indexOf("async function uploadDashcamSegments("), source.indexOf("async function uploadRecentDashcamSegments("));

async function runUpload({ reasonSupported, note = null, problemAt = null }) {
  const requests = [];
  const confirms = [];
  const context = vm.createContext({
    dashcamUploadActiveJobId: null,
    getRememberedDashcamUploadJob: () => null,
    getUIText,
    escapeHtml,
    showAppToast: (message) => { throw new Error(message); },
    openAppDialog: async () => "default",
    appConfirm: async (_message, options) => { confirms.push(options.messageHtml); return true; },
    dashcamUploadConfirmHtml: () => "summary",
    dashcamUploadStats,
    formatLogBytes: String,
    dashcamDateParts: () => ({ time: "19:48:12" }),
    uploadReasonFormHtml,
    bindUploadReasonForm: (root, at) => { assert.equal(root, "dialog-body"); assert.deepEqual(at, problemAt); return () => note; },
    document: { getElementById: (id) => (id === "appDialogBody" ? "dialog-body" : null) },
    postJson: async (url, body) => {
      requests.push({ url, ...body });
      if (url.endsWith("/summary")) {
        return { reasonSupported, summaries: [{ segment: "route--0", files: [{ name: "rlog.zst", size: 20 }] }] };
      }
      return { job_id: "job" };
    },
    rememberDashcamUploadJob() {},
    clearRememberedDashcamUploadJob() {},
    pollDashcamUploadJob: async () => ({ ok: true, uploaded: 1, total: 1, results: [] }),
    isDashcamUploadCanceledError: () => false,
  });
  vm.runInContext(uploadFunction, context);
  await context.uploadDashcamSegments(["route--0"], {
    showProgress: false, showResult: false, showSuccessToast: false, problemAt,
  });
  return { requests, confirms };
}

test("the note form and the note go only where the server takes them", async () => {
  const problemAt = { segment: "route--0", offset: 12, epoch: 1014 };
  const note = { tags: ["brake"], text: "저속", at: problemAt };
  const on = await runUpload({ reasonSupported: true, note, problemAt });
  assert.match(on.confirms[0], /^summary<section class="app-dialog__reason" data-upload-reason/);
  assert.match(on.confirms[0], /19:48:12 \(0:12 into the clip\)/);
  assert.deepEqual(on.requests[1].reason, note);
  assert.equal(on.requests[1].url, "/api/dashcam/upload/start");

  const off = await runUpload({ reasonSupported: false, note, problemAt });
  assert.equal(off.confirms[0], "summary");
  assert.equal("reason" in off.requests[1], false);

  const empty = await runUpload({ reasonSupported: true, note: null });
  assert.equal("reason" in empty.requests[1], false);
});
