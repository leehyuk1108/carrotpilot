import assert from "node:assert/strict";
import test from "node:test";

import { aheadRows, canRetry, describe, optionLabel } from "../src/features/tools/internal_model.js";

const models = [
  { id: "CD210", name: "CD210", stock: true, recommended: false, experimental: false },
  { id: "RDF", name: "RDF", stock: false, recommended: true, experimental: true },
];
const base = { ok: true, models, requested: "RDF", active: "CD210", can_select: true };

test("options name the stock and experimental models", () => {
  const label = (key) => ({ stock: "기본 모델", recommended: "추천", experimental: "실험" })[key];
  assert.equal(optionLabel(models[0], label), "CD210 (기본 모델)");
  assert.equal(optionLabel(models[1], label), "RDF (추천, 실험)");
});

test("a prepared model is marked in the list, the stock model is not", () => {
  const label = (key) => ({ stock: "기본 모델", at_once: "준비됨" })[key];
  assert.equal(optionLabel({ ...models[1], recommended: false, experimental: false, prepared: true }, label), "RDF (준비됨)");
  assert.equal(optionLabel({ ...models[0], prepared: true }, label), "CD210 (기본 모델)");
});

test("models asked for ahead of time say what they wait for", () => {
  const rows = (row, more = {}) => aheadRows({ ...base, requested: "CD210", ahead: [{ id: "RDF", failed: "", ...row }], ...more });
  assert.deepEqual(rows({}).map((r) => [r.key, r.name, r.tone, r.retry]), [["RDF", "RDF", "", false]]);
  assert.match(rows({ phase: "downloading", fraction: 0.25 })[0].state, /25%/);
  assert.equal(rows({ phase: "compiling", started_at: 1 })[0].tone, "running");
  assert.equal(rows({ phase: "error", error_code: "waiting_offroad" })[0].tone, "");
  assert.deepEqual(rows({ failed: "contract" }).map((r) => [r.tone, r.retry]), [["failed", true]]);
  assert.deepEqual(rows({}, { requested: "RDF" }), []);
  assert.deepEqual(aheadRows({ ...base }), []);
});

test("stock selection says when the stock model takes over", () => {
  assert.deepEqual(describe({ ...base, requested: "CD210", active: "CD210" }), { state: "stock", detailKey: "stock_detail" });
  assert.deepEqual(describe({ ...base, requested: "CD210", active: "RDF" }), { state: "stock", detailKey: "stock_next_detail" });
});

test("a ready model is active only when modeld used it", () => {
  assert.deepEqual(describe({ ...base, phase: "ready", active: "RDF" }), { state: "active", detailKey: "active_detail" });
  assert.deepEqual(describe({ ...base, phase: "ready", active: "RDF", in_use: false }), { state: "ready", detailKey: "ready_detail" });
  assert.deepEqual(describe({ ...base, phase: "ready" }), { state: "ready", detailKey: "ready_detail" });
  assert.deepEqual(describe({ ...base, phase: "ready", fallback_reason: "crashed" }), { state: "ready", detailKey: "fallback_crashed" });
  assert.deepEqual(describe({ ...base, phase: "ready", fallback_reason: "runtime_failed" }), { state: "ready", detailKey: "fallback_runtime_failed" });
  assert.deepEqual(describe({ ...base, phase: "ready", fallback_reason: "new-reason" }), { state: "ready", detailKey: "ready_detail" });
});

test("progress and failures map to their own messages", () => {
  assert.deepEqual(describe({ ...base, phase: "compiling" }), { state: "compiling", detailKey: "compiling_detail" });
  assert.deepEqual(describe({ ...base, phase: "error", error_code: "contract" }), { state: "error", detailKey: "failure_contract" });
  assert.deepEqual(describe({ ...base, phase: "error", error_code: "odd" }), { state: "error", detailKey: "failure_unknown" });
  assert.deepEqual(describe({ ...base, phase: undefined }), { state: "waiting", detailKey: "waiting_detail" });
});

test("with the live switch on, a ready selection switches as soon as openpilot is disengaged", () => {
  const live = { ...base, live_switch: true, onroad: true };
  assert.deepEqual(describe({ ...live, phase: "ready" }), { state: "live", detailKey: "live_detail" });
  assert.deepEqual(describe({ ...live, requested: "CD210", active: "RDF" }), { state: "live", detailKey: "live_stock_detail" });
  // already running, blocked or not compiled yet: no live switch is announced
  assert.deepEqual(describe({ ...live, phase: "ready", active: "RDF" }), { state: "active", detailKey: "active_detail" });
  assert.deepEqual(describe({ ...live, phase: "ready", fallback_reason: "crashed" }), { state: "ready", detailKey: "fallback_crashed" });
  assert.deepEqual(describe({ ...live, phase: "compiling" }), { state: "compiling", detailKey: "compiling_detail" });
  assert.deepEqual(describe({ ...live, phase: undefined }), { state: "waiting", detailKey: "waiting_detail" });
});

test("with the live switch off (the default) nothing announces a switch while driving", () => {
  assert.deepEqual(describe({ ...base, phase: "ready", onroad: true }), { state: "ready", detailKey: "ready_detail" });
  assert.deepEqual(describe({ ...base, requested: "CD210", active: "RDF", onroad: true }), { state: "stock", detailKey: "stock_next_detail" });
});

test("the requested model can be applied again only to retry a failure or a crash block", () => {
  assert.equal(canRetry({ ...base, phase: "ready" }), false);
  assert.equal(canRetry({ ...base, phase: "ready", fallback_reason: "crashed" }), true);
  assert.equal(canRetry({ ...base, phase: "ready", fallback_reason: "load_failed" }), true);
  assert.equal(canRetry({ ...base, phase: "ready", fallback_reason: "runtime_failed" }), true);
  assert.equal(canRetry({ ...base, phase: "ready", fallback_reason: "stale_build" }), false);
  assert.equal(canRetry({ ...base, phase: "error", error_code: "compile" }), true);
  assert.equal(canRetry({ ...base, requested: "CD210", phase: "error" }), false);
});

test("compile now: the waiting compile and the compile with the driving models off read differently", () => {
  const base = { ok: true, models: [{ id: "CD210", stock: true }, { id: "RDF" }], requested: "RDF", active: "CD210" };
  assert.deepEqual(describe({ ...base, phase: "error", error_code: "deferred" }), { state: "error", detailKey: "failure_deferred" });
  assert.deepEqual(describe({ ...base, phase: "error", error_code: "deferred_now" }), { state: "error", detailKey: "failure_deferred_now" });
  assert.deepEqual(describe({ ...base, phase: "compiling", compile_now: true }), { state: "compiling", detailKey: "compile_now_detail" });
  assert.deepEqual(describe({ ...base, phase: "compiling" }), { state: "compiling", detailKey: "compiling_detail" });
});

test("compile now strings exist in every language", async () => {
  const fs = await import("node:fs");
  for (const lang of ["ko", "en", "zh"]) {
    const text = fs.readFileSync(new URL(`../js/translations/${lang}.js`, import.meta.url), "utf8");
    for (const key of ["compile_now", "compile_now_confirm", "compile_now_started", "compile_now_detail", "failure_deferred", "failure_deferred_now", "failure_killed"]) {
      assert.ok(text.includes(`internal_model_${key}:`), `${lang} ${key}`);
    }
  }
});
