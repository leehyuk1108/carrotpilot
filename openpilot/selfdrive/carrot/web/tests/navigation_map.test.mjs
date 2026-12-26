import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";

const source = await readFile(new URL("../js/pages/navigation_map.js", import.meta.url), "utf8");
const html = await readFile(new URL("../navigation.html", import.meta.url), "utf8");
const index = await readFile(new URL("../index.html", import.meta.url), "utf8");
const settle = () => new Promise((resolve) => setImmediate(resolve));
const deferred = () => {
  let resolve, reject;
  const promise = new Promise((yes, no) => { resolve = yes; reject = no; });
  return { promise, resolve, reject };
};
const initial = {
  map_ready: false, model_input_ready: false,
  pipeline_status: "model_status_missing", navigation_source: "network", source_scope: "configured",
  reason: "model_status_missing", map_navigation_source: "network-v2", map_route_id: "123", map_provenance_valid_for_ms: 1500,
};
function response(value, status = 200, headers = {}, blob = { size: 12 }) {
  if (headers["X-Nav-Map-Status"] === "ready") {
    headers = { "X-Nav-Map-Source": "network-v2", "X-Nav-Map-Route": "123", "X-Nav-Map-Valid-For-Ms": "1500", ...headers };
  }
  return {
    ok: status >= 200 && status < 300, status,
    json: async () => value, blob: async () => blob,
    headers: { get: (name) => headers[name] || null },
  };
}

class Element {
  constructor() {
    this.textContent = ""; this.value = ""; this.hidden = false; this.disabled = false;
    this.children = []; this.events = new Map(); this.attributes = {};
  }
  set innerHTML(_) { throw new Error("Unsafe HTML rendering"); }
  addEventListener(name, callback) { this.events.set(name, callback); }
  fire(name, event = {}) { return this.events.get(name)?.({ preventDefault() {}, ...event }); }
  append(...children) { this.children.push(...children); }
  replaceChildren(...children) { this.children = children; }
  setAttribute(name, value) { this.attributes[name] = value; }
  removeAttribute(name) { delete this[name]; delete this.attributes[name]; }
}

async function page({ state = {}, fetcher, language = "en", storageThrows = false } = {}) {
  let saved = { ...initial, ...state };
  const elements = new Map([...html.matchAll(/id="([^"]+)"/g)].map((match) => [match[1], new Element()]));
  const window = new Element(), document = new Element(), requests = [], revoked = [], timers = new Map();
  document.hidden = false;
  document.documentElement = {};
  document.getElementById = (id) => elements.get(id);
  document.createElement = () => new Element();
  let blobId = 0, timerId = 0, clock = 1000;
  const context = {
    document, window, navigator: { language }, AbortController, URLSearchParams, performance: { now: () => clock },
    localStorage: { getItem() { if (storageThrows) throw new Error("blocked storage"); return language; } },
    URL: { createObjectURL: () => `blob:${++blobId}`, revokeObjectURL: (url) => revoked.push(url) },
    setTimeout: (fn, delay) => { timers.set(++timerId, { fn, delay }); return timerId; },
    clearTimeout: (id) => timers.delete(id),
    fetch: async (url, options = {}) => {
      requests.push({ url, options });
      const override = fetcher?.(url, options, requests.length);
      if (override !== undefined) return await override;
      if (url === "/api/navigation/status") return response(saved);
      if (url === "/api/navigation/map.png") return response(null, 204, { "X-Nav-Map-Status": "waiting" });
      throw new Error(`Unexpected request ${url}`);
    },
  };
  vm.runInNewContext(source, context);
  await settle();
  const element = (id) => elements.get(id);
  return {
    element, document, window, requests, revoked, timers,
    setSaved: (value) => { saved = { ...saved, ...value }; },
    pass: (ms) => { clock += ms; },
    refresh: async () => { await element("refresh").fire("click"); await settle(); },
  };
}
const polls = (p) => [...p.timers.values()].filter(({ delay }) => delay === 1000);
const ready = {
  pipeline_status: "ready", model_input_ready: true, model_status_fresh: true, model_active: true,
  nav_model: true, nav_input_supported: true, nav_route_available: true, nav_tbt_available: true, nav_map_available: true,
  model_provenance_verified: true, model_navigation_source: "network-v2", model_route_id: "123",
  model_input_valid_for_ms: 1500,
};

test("Navdy configured and missing optional navigation input remain distinct", async () => {
  const p = await page({ state: { navigation_source: "navdy",
    pipeline_status: "route_unavailable" }, fetcher: (url) => url.endsWith("map.png")
    ? response(null, 204, { "X-Nav-Map-Status": "route" }) : undefined });
  assert.match(p.element("sourceLabel").textContent, /Configured/);
  assert.match(p.element("sourceStatus").textContent, /Navdy.*runtime unverified/);
  assert.equal(p.element("pipelineStatus").textContent, "Complete route unavailable");
  assert.match(p.element("pipelineReason").textContent, /Camera inference is independent/);
  assert.match(p.element("mapStatus").textContent, /Complete route unavailable/);
  assert.equal(p.element("map").hidden, true);
  assert.equal(p.requests.length, 2);
  assert.ok(p.requests.every(({ url, options }) => url.startsWith("/api/navigation/") && !options.method
    && options.cache === "no-store" && options.redirect === "error"), "the page only reads");
  assert.equal(p.timers.size, 1, "only one visible-page refresh, no abandoned deadlines");
  assert.equal(polls(p).length, 1);
});

test("out-of-order status reads cannot restore an obsolete source", async () => {
  const first = deferred();
  const p = await page({ fetcher: (url, _, count) => count === 1 ? first.promise : undefined });
  p.setSaved({ navigation_source: "navdy" });
  await p.refresh();
  first.resolve(response(initial));
  await settle();
  assert.match(p.element("sourceStatus").textContent, /Navdy/);
});

test("status failure clears the stale map, says so without leaking the exception and is retried", async () => {
  let offline = false;
  const p = await page({ state: ready, fetcher: (url) => offline && url.endsWith("status") ? Promise.reject(new Error("secret")) : undefined });
  offline = true;
  await p.refresh();
  assert.equal(p.element("sourceStatus").textContent, "Unknown");
  assert.match(p.element("pipelineReason").textContent, /Service unavailable/);
  assert.doesNotMatch(p.element("pipelineReason").textContent, /secret/);
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  assert.equal(p.element("map").hidden, true);
  assert.equal(polls(p).length, 1);
  assert.match(p.element("pipelineStatus").textContent, /unverified/);
});

test("204 waiting is explicit, with no image decoding and one bounded refresh", async () => {
  const p = await page({ state: { pipeline_status: "unknown" } });
  assert.equal(p.requests.length, 2);
  assert.match(p.element("mapStatus").textContent, /Waiting for map rendering/);
  assert.equal(p.element("map").src, undefined);
  assert.equal(p.timers.size, 1);
  assert.equal(polls(p).length, 1);
});

test("a ready PNG is a preview only and loses its URL when unavailable or unloaded", async () => {
  let available = true;
  const p = await page({ state: { pipeline_status: "unknown", map_ready: true, model_input_ready: true },
    fetcher: (url) => url.endsWith("map.png") ? available
      ? response(null, 200, { "X-Nav-Map-Status": "ready", "Content-Type": "image/png" })
      : response(null, 204, { "X-Nav-Map-Status": "stale" }) : undefined });
  assert.equal(p.element("map").src, "blob:1");
  assert.equal(p.element("map").hidden, false);
  assert.match(p.element("previewNote").textContent, /Model input status checked separately/);
  assert.match(p.element("pipelineStatus").textContent, /unverified/);
  available = false;
  p.setSaved({ pipeline_status: "model_status_stale" });
  p.pass(3000);
  await p.refresh();
  assert.deepEqual(p.revoked, ["blob:1"]);
  assert.equal(p.element("map").src, undefined);
  assert.equal(p.element("map").hidden, true);
  assert.equal(p.requests.filter(({ url }) => url.endsWith("map.png")).length, 2);
  assert.match(p.element("mapStatus").textContent, /expired/);
});

test("late preview cannot replace a newer unavailable state", async () => {
  const map = deferred();
  let first = true;
  const p = await page({ fetcher: (url) => url.endsWith("map.png") && first ? map.promise : undefined });
  first = false;
  p.setSaved({ pipeline_status: "model_status_stale" });
  await p.refresh();
  map.resolve(response(null, 200, { "X-Nav-Map-Status": "ready", "Content-Type": "image/png" }));
  await settle();
  assert.equal(p.element("map").hidden, true);
  assert.equal(p.element("map").src, undefined);
});

test("non-PNG previews, empty images and decode errors do not masquerade as a map", async () => {
  for (const [type, size] of [["text/html", 12], ["image/png", 0]]) {
    const p = await page({ state: { pipeline_status: "unknown" }, fetcher: (url) => url.endsWith("map.png")
      ? response(null, 200, { "X-Nav-Map-Status": "ready", "Content-Type": type }, { size }) : undefined });
    assert.equal(p.element("map").hidden, true);
  }
  const p = await page({ state: { pipeline_status: "unknown" }, fetcher: (url) => url.endsWith("map.png")
    ? response(null, 200, { "X-Nav-Map-Status": "ready", "Content-Type": "image/png" }) : undefined });
  p.element("map").fire("error");
  assert.equal(p.element("map").hidden, true);
  assert.match(p.element("mapStatus").textContent, /could not be decoded/);
  assert.deepEqual(p.revoked, ["blob:1"]);
});

test("hidden tabs do not poll; pagehide cancels requests and pageshow refreshes", async () => {
  const p = await page();
  p.document.hidden = true;
  p.document.fire("visibilitychange");
  assert.equal(p.requests.length, 2);
  assert.equal(p.timers.size, 0);
  p.window.fire("pagehide");
  assert.equal(p.requests.length, 2);
  p.document.hidden = false;
  p.window.fire("pageshow", { persisted: true });
  await settle();
  assert.equal(p.requests.length, 4);
  assert.equal(polls(p).length, 1);
});

test("only a fresh active supported N16 with every input can report ready", async () => {
  const p = await page({ state: ready });
  assert.equal(p.element("pipelineStatus").textContent, "N16 navigation input ready");
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "true");
  assert.equal(p.element("map").hidden, true, "model input does not require a web PNG");
  for (const key of ["model_input_ready", "model_status_fresh", "model_active", "nav_model", "nav_input_supported",
    "nav_route_available", "nav_tbt_available", "nav_map_available", "model_provenance_verified"]) {
    for (const value of [false, undefined, "true", 1]) {
      p.setSaved({ ...ready, [key]: value });
      await p.refresh();
      assert.match(p.element("pipelineStatus").textContent, /unverified/);
      assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
    }
  }
  p.setSaved({ ...ready, navigation_source: "navdy" });
  await p.refresh();
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
});

test("fresh matched Navdy provenance enables only read-only map and actual model status", async () => {
  const state = { ...ready, navigation_source: "navdy",
    map_provenance_verified: true, map_navigation_source: "navdy", map_route_id: "18446744073709551615",
    model_navigation_source: "navdy", model_route_id: "18446744073709551615" };
  const p = await page({ state, fetcher: (url) => url.endsWith("map.png") ? response(null, 200,
    { "X-Nav-Map-Status": "ready", "Content-Type": "image/png", "X-Nav-Map-Source": "navdy",
      "X-Nav-Map-Route": state.map_route_id }) : undefined });
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "true");
  assert.match(p.element("sourceStatus").textContent, /Navdy.*current route verified/);
  assert.equal(p.element("map").hidden, false);
  p.setSaved({ pipeline_status: "model_inactive", model_active: false, model_input_ready: false });
  await p.refresh();
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  assert.match(p.element("pipelineStatus").textContent, /model inactive/);
  assert.equal(p.element("map").hidden, false);
});

test("preview source and exact route must match the status snapshot including source changes in flight", async () => {
  for (const headers of [
    { "X-Nav-Map-Source": "network-v2", "X-Nav-Map-Route": "123" },
    { "X-Nav-Map-Source": "navdy", "X-Nav-Map-Route": "124" },
    { "X-Nav-Map-Source": "navdy", "X-Nav-Map-Route": null },
    { "X-Nav-Map-Source": null, "X-Nav-Map-Route": "123" },
  ]) {
    const p = await page({ state: { navigation_source: "navdy", map_navigation_source: "navdy" },
      fetcher: (url) => url.endsWith("map.png") ? response(null, 200,
        { "X-Nav-Map-Status": "ready", "Content-Type": "image/png", ...headers }) : undefined });
    assert.equal(p.element("map").hidden, true);
    assert.match(p.element("mapStatus").textContent, /Route or navigation source changed/);
  }
});

test("model route identity must match current renderer metadata, not merely a ready flag", async () => {
  for (const changes of [{ model_route_id: "124" }, { model_route_id: 123 }, { model_route_id: undefined },
    { model_navigation_source: "network-v1" }, { map_navigation_source: undefined }, { map_route_id: undefined }]) {
    const p = await page({ state: { ...ready, ...changes } });
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  }
});

test("displayed model readiness and PNG expire even when further requests stop", async () => {
  const p = await page({ state: ready, fetcher: (url) => url.endsWith("map.png") ? response(null, 200,
    { "X-Nav-Map-Status": "ready", "Content-Type": "image/png" }) : undefined });
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "true");
  assert.equal(p.element("map").hidden, false);
  const expiries = [...p.timers.values()].filter(({ delay }) => delay === 3000);
  assert.equal(expiries.length, 3);
  assert.match(p.element("sourceStatus").textContent, /current route verified/);
  expiries.forEach(({ fn }) => fn());
  assert.match(p.element("sourceStatus").textContent, /runtime unverified/);
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  assert.match(p.element("pipelineStatus").textContent, /expired/);
  assert.equal(p.element("map").hidden, true);
  assert.match(p.element("mapStatus").textContent, /expired/);
});

const png = (headers = {}) => response(null, 200, { "X-Nav-Map-Status": "ready", "Content-Type": "image/png", ...headers });

test("a map and a readiness that work never blink from one answer to the next", async () => {
  let map = null;
  const p = await page({ state: ready, fetcher: (url) => url.endsWith("map.png") ? map?.promise ?? png() : undefined });
  for (let i = 2; i < 6; i++) {
    map = deferred();
    p.pass(1100);
    const refreshing = p.refresh();
    await settle();
    assert.equal(p.element("map").hidden, false, "while the next one is on its way");
    assert.equal(p.element("mapStatus").hidden, true);
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], "true");
    map.resolve(png());
    await refreshing;
    await settle();
    assert.equal(p.element("map").src, `blob:${i}`);
    assert.deepEqual(p.revoked.at(-1), `blob:${i - 1}`, "one picture is kept, not all of them");
  }
});

test("answers that fall between two messages are waited out, what lasts is said", async () => {
  let map = png();
  const p = await page({ state: ready, fetcher: (url) => url.endsWith("map.png") ? map : undefined });
  assert.equal(p.element("map").hidden, false);
  map = response(null, 204, { "X-Nav-Map-Status": "instruction" });
  p.setSaved({ pipeline_status: "context_expired", model_input_ready: false, nav_tbt_available: false, map_route_id: "" });
  for (const ms of [1100, 1100]) {
    p.pass(ms);
    await p.refresh();
    assert.equal(p.element("map").hidden, false);
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], "true");
  }
  const over = [...p.timers.values()].filter(({ delay }) => delay === 3000);
  p.pass(1100);
  await p.refresh();
  assert.equal(p.element("map").hidden, true);
  assert.match(p.element("mapStatus").textContent, /turn guidance unavailable/);
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  assert.match(p.element("pipelineStatus").textContent, /guidance expired/);
  assert.match(p.element("sourceStatus").textContent, /runtime unverified/);
  assert.equal(over.length, 3, "the first of them did not start the time again");
});

test("without a next answer the end says what was wrong last", async () => {
  let map = png();
  const p = await page({ state: ready, fetcher: (url) => url.endsWith("map.png") ? map : undefined });
  map = response(null, 204, { "X-Nav-Map-Status": "position" });
  p.setSaved({ pipeline_status: "tbt_unavailable", model_input_ready: false });
  p.pass(1100);
  await p.refresh();
  [...p.timers.values()].filter(({ delay }) => delay === 3000).forEach(({ fn }) => fn());
  assert.match(p.element("mapStatus").textContent, /GPS position unavailable/);
  assert.match(p.element("pipelineStatus").textContent, /turn guidance unavailable/);
});

test("a cancelled or another route, another source and a model that is off are shown at once", async () => {
  for (const [state, status, mapText, inputText] of [
    [{ pipeline_status: "route_unavailable", map_route_id: "" }, "route", /Complete route unavailable/, /Complete route unavailable/],
    [{ pipeline_status: "context_expired", map_route_id: "124" }, "instruction", /turn guidance unavailable/, /guidance expired/],
    [{ pipeline_status: "provenance_unverified", navigation_source: "navdy", map_route_id: "" }, "provenance_unverified", /unverified/, /unverified/],
    [{ pipeline_status: "model_inactive", model_active: false, map_route_id: "" }, "offroad", /currently unavailable/, /inactive/],
  ]) {
    let map = png();
    const p = await page({ state: ready, fetcher: (url) => url.endsWith("map.png") ? map : undefined });
    assert.equal(p.element("map").hidden, false);
    map = response(null, 204, { "X-Nav-Map-Status": status });
    p.setSaved({ model_input_ready: false, ...state });
    p.pass(100);
    await p.refresh();
    assert.equal(p.element("map").hidden, true);
    assert.match(p.element("mapStatus").textContent, mapText);
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
    assert.match(p.element("pipelineStatus").textContent, inputText);
  }
});

test("a route that is over or changed takes the old map away, whoever knows it first", async () => {
  for (const [state, map, mapText, inputText] of [
    // the model has let go of the route, the renderer is about to
    [{ pipeline_status: "route_unavailable", map_reason: "context_changed", map_route_id: "" },
      () => response(null, 204, { "X-Nav-Map-Status": "context_changed" }), /Complete route unavailable/, /Complete route unavailable/],
    [{ pipeline_status: "route_unavailable", map_reason: "ready" }, png, /Complete route unavailable/, /Complete route unavailable/],
    // the renderer has, the model reports later
    [{ pipeline_status: "route_unavailable", map_reason: "route", map_route_id: "" },
      () => response(null, 204, { "X-Nav-Map-Status": "route" }), /Complete route unavailable/, /Complete route unavailable/],
    // the model has the next route, the renderer still draws the old one
    [{ pipeline_status: "route_changed", map_reason: "ready" }, png, /source changed/, /source changed/],
    // no model at all
    [{ pipeline_status: "model_inactive", model_active: false, map_reason: "route", map_route_id: "" },
      () => response(null, 204, { "X-Nav-Map-Status": "route" }), /Complete route unavailable/, /inactive/],
  ]) {
    let next = png;
    const p = await page({ state: { ...ready, map_reason: "ready", map_provenance_verified: true }, fetcher: (url) => url.endsWith("map.png") ? next() : undefined });
    assert.equal(p.element("map").hidden, false);
    next = map;
    p.setSaved({ model_input_ready: false, model_provenance_verified: false, map_provenance_verified: map === png, ...state });
    p.pass(300);
    await p.refresh();
    assert.equal(p.element("map").hidden, true);
    assert.match(p.element("mapStatus").textContent, mapText);
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
    assert.match(p.element("pipelineStatus").textContent, inputText);
    assert.match(p.element("sourceStatus").textContent, /runtime unverified/);
    assert.equal(p.requests.at(-1).url, "/api/navigation/map.png", "the renderer is kept at work");
  }
});

test("a renderer that says nothing leaves the old map only while the model names no other route", async () => {
  const silent = { pipeline_status: "provenance_unverified", map_reason: "stale", map_provenance_verified: false,
    map_navigation_source: "", map_route_id: "", model_input_ready: false, model_provenance_verified: false,
    model_navigation_source: "", model_route_id: "", nav_route_available: false, nav_tbt_available: false, nav_map_available: false };
  for (const [named, kept] of [["", true], ["123", true], ["124", false]]) {
    let next = png;
    const p = await page({ state: { ...ready, map_provenance_verified: true }, fetcher: (url) => url.endsWith("map.png") ? next() : undefined });
    next = () => response(null, 204, { "X-Nav-Map-Status": "stale", "X-Nav-Map-Input": "network" });
    p.setSaved({ ...silent, model_named_source: named && "network-v2", model_named_route_id: named });
    p.pass(300);
    await p.refresh();
    assert.equal(p.element("map").hidden, !kept, named);
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], String(kept));
    assert.match(p.element("sourceStatus").textContent, kept ? /current route verified/ : /runtime unverified/);
    if (!kept) assert.match(p.element("mapStatus").textContent, /source changed/);
    // Naming it is no verification: nothing comes on, and nothing stays longer than from its last good answer.
    await p.refresh();
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], String(kept));
    for (const { fn, delay } of [...p.timers.values()]) if (delay === 3000) fn();
    assert.equal(p.element("map").hidden, true);
    assert.match(p.element("sourceStatus").textContent, /runtime unverified/);
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  }
});

test("a map answer from another configured source shows that source's name at once", async () => {
  for (const [configured, name] of [["navdy", /^Navdy/], ["unknown", /^Unknown/]]) {
    let next = png;
    const p = await page({ state: { ...ready, map_provenance_verified: true }, fetcher: (url) => url.endsWith("map.png") ? next() : undefined });
    assert.match(p.element("sourceStatus").textContent, /^Network . current route verified/);
    next = () => response(null, 204, { "X-Nav-Map-Status": "waiting", "X-Nav-Map-Input": configured });
    p.pass(300);
    await p.refresh();
    assert.match(p.element("sourceStatus").textContent, name);
    assert.match(p.element("sourceStatus").textContent, /runtime unverified/);
    assert.equal(p.element("map").hidden, true);
    assert.match(p.element("mapStatus").textContent, /source changed/);
  }
});

test("an answer that ran out on its way neither blinks nor holds what is shown any longer", async () => {
  let slow = null;
  const p = await page({ state: { ...ready, map_provenance_verified: true },
    fetcher: (url) => url.endsWith("map.png") ? png() : slow?.promise });
  const deadline = (delay) => [...p.timers.entries()].filter(([, timer]) => timer.delay === delay).map(([id]) => id);
  const [route, input] = deadline(3000);
  slow = deferred();
  p.pass(400);
  p.refresh();
  p.pass(2200);  // longer than the 1500 ms it was good for
  slow.resolve(response({ ...initial, ...ready, map_provenance_verified: true }));
  slow = null;
  await settle();
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "true");
  assert.match(p.element("sourceStatus").textContent, /current route verified/);
  assert.ok(p.timers.has(route) && p.timers.has(input), "their deadlines are still those of the last good answer");
  p.timers.get(input).fn();
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  assert.match(p.element("pipelineStatus").textContent, /Model status expired/);
});

test("the same late answer turns nothing on", async () => {
  const late = deferred();
  const p = await page({ fetcher: (url) => url.endsWith("status") ? late.promise : undefined });
  p.pass(2200);
  late.resolve(response({ ...initial, ...ready, map_provenance_verified: true }));
  await settle();
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  assert.match(p.element("sourceStatus").textContent, /runtime unverified/);
});

test("a route whose verification ran out on its way is not said to be verified", async () => {
  // Codex 2026-12-26: seen 1.7 s ago, 299 ms left, and 1.3 s on its way
  const late = deferred();
  const p = await page({ fetcher: (url) => url.endsWith("status") ? late.promise : undefined });
  p.pass(1300);
  late.resolve(response({ ...initial, ...ready, map_provenance_verified: true, map_provenance_valid_for_ms: 299, model_input_valid_for_ms: 299 }));
  await settle();
  assert.match(p.element("sourceStatus").textContent, /runtime unverified/);
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  assert.ok(![...p.timers.values()].some((timer) => timer.delay === 3000));
});

test("the next route that renderer and model both have is shown at once", async () => {
  // Codex 2026-12-26: everything went away for a second first
  const next = { map_route_id: "124", model_route_id: "124", model_named_source: "network-v2", model_named_route_id: "124" };
  let route = "123";
  const p = await page({ state: { ...ready, map_provenance_verified: true, model_named_source: "network-v2", model_named_route_id: "123" },
    fetcher: (url) => url.endsWith("map.png") ? response(null, 200, { "Content-Type": "image/png", "X-Nav-Map-Status": "ready",
      "X-Nav-Map-Input": "network", "X-Nav-Map-Route": route }) : undefined });
  assert.equal(p.element("map").hidden, false);
  route = "124";
  p.setSaved(next);
  await p.refresh();
  await settle();
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "true");
  assert.equal(p.element("map").hidden, false);
  assert.match(p.element("sourceStatus").textContent, /current route verified/);
});

test("the old picture does not wait for the next one beside another source or route", async () => {
  for (const state of [{ navigation_source: "navdy" }, { map_route_id: "124", model_route_id: "124" }]) {
    let slow = null;
    const p = await page({ state: ready, fetcher: (url) => url.endsWith("map.png") ? slow?.promise ?? png() : undefined });
    assert.equal(p.element("map").hidden, false);
    slow = deferred();
    p.setSaved(state);
    p.pass(300);
    p.refresh();
    await settle();
    assert.equal(p.element("map").hidden, true);
    assert.match(p.element("mapStatus").textContent, /source changed/);
    slow.resolve(png({ "X-Nav-Map-Route": "123" }));
    await settle();
    assert.equal(p.element("map").hidden, state.map_route_id === "124" || state.navigation_source === "navdy");
  }
});

test("a map answer that is the first to know of another route ends the old one everywhere", async () => {
  const gone = (headers) => () => response(null, 204, { "X-Nav-Map-Input": "network", ...headers });
  for (const [answer, text] of [
    [gone({ "X-Nav-Map-Status": "route" }), /Complete route unavailable/],
    [gone({ "X-Nav-Map-Status": "context_changed", "X-Nav-Map-Source": "network-v2", "X-Nav-Map-Route": "124" }), /source changed/],
    [gone({ "X-Nav-Map-Status": "instruction", "X-Nav-Map-Source": "network-v1", "X-Nav-Map-Route": "123" }), /source changed/],
    [gone({ "X-Nav-Map-Status": "provenance_unverified", "X-Nav-Map-Input": "navdy" }), /source changed/],
    [() => png({ "X-Nav-Map-Route": "124" }), /source changed/],
  ]) {
    for (const model of [ready, { pipeline_status: "model_inactive", model_active: false }]) {
      let next = png;
      const p = await page({ state: { ...model, map_provenance_verified: true }, fetcher: (url) => url.endsWith("map.png") ? next() : undefined });
      assert.equal(p.element("map").hidden, false);
      assert.match(p.element("sourceStatus").textContent, /current route verified/);
      next = answer;
      p.pass(300);
      await p.refresh();
      assert.equal(p.element("map").hidden, true);
      assert.match(p.element("mapStatus").textContent, text);
      assert.match(p.element("sourceStatus").textContent, /runtime unverified/);
      assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
      assert.match(p.element("pipelineStatus").textContent, model === ready ? text : /inactive/);
      assert.equal(p.timers.size, 1, "no deadline of the old route is left");
    }
  }
});

test("a map answer without a picture of the same route takes nothing away", async () => {
  let next = png;
  const p = await page({ state: { ...ready, map_provenance_verified: true }, fetcher: (url) => url.endsWith("map.png") ? next() : undefined });
  for (const identity of [{}, { "X-Nav-Map-Source": "network-v2", "X-Nav-Map-Route": "123" }]) {
    next = () => response(null, 204, { "X-Nav-Map-Status": "context_changed", "X-Nav-Map-Input": "network", ...identity });
    p.pass(1000);
    await p.refresh();
    assert.equal(p.element("map").hidden, false);
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], "true");
    assert.match(p.element("sourceStatus").textContent, /current route verified/);
  }
});

test("a page that comes back does not say verified before it has asked", async () => {
  for (const way of ["tab", "history"]) {
    let slow = null;
    const p = await page({ state: { ...ready, map_provenance_verified: true }, fetcher: (url) => slow ? slow.promise : url.endsWith("map.png") ? png() : undefined });
    assert.match(p.element("sourceStatus").textContent, /current route verified/);
    if (way === "tab") { p.document.hidden = true; p.document.fire("visibilitychange"); } else p.window.fire("pagehide");
    assert.doesNotMatch(p.element("sourceStatus").textContent, /verified/);
    p.pass(60000);
    slow = deferred();
    if (way === "tab") { p.document.hidden = false; p.document.fire("visibilitychange"); } else p.window.fire("pageshow", { persisted: true });
    await settle();
    assert.equal(p.element("sourceStatus").textContent, "Checking");
    assert.equal(p.element("map").hidden, true);
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  }
});

test("a map answer after the status has failed leaves the failure on the screen", async () => {
  const map = deferred();
  let failing = false;
  const p = await page({ state: ready, fetcher: (url) => url.endsWith("map.png") ? map.promise : failing ? Promise.reject(new Error("down")) : undefined });
  failing = true;
  await p.refresh();
  map.resolve(png());
  await settle();
  assert.equal(p.element("map").hidden, true);
  assert.match(p.element("mapStatus").textContent, /Service unavailable/);
});

test("a route is said to be verified for 3 s after it last was", async () => {
  const p = await page({ state: { ...ready, map_provenance_verified: true } });
  p.setSaved({ pipeline_status: "context_expired", model_input_ready: false, model_provenance_verified: false, map_provenance_verified: false, map_route_id: "" });
  p.pass(1100);
  await p.refresh();
  assert.match(p.element("sourceStatus").textContent, /current route verified/);
  [...p.timers.values()].filter(({ delay }) => delay === 3000).forEach(({ fn }) => fn());
  assert.match(p.element("sourceStatus").textContent, /runtime unverified/);
  await p.refresh();
  assert.match(p.element("sourceStatus").textContent, /runtime unverified/);
});

test("missing or invalid display deadlines cannot keep stale readiness or images visible", async () => {
  for (const lifetime of [undefined, null, 0, -1, "1500", Infinity, NaN, 2501]) {
    const p = await page({ state: { ...ready, model_input_valid_for_ms: lifetime } });
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  }
  for (const lifetime of [null, "0", "-1", "2001", "Infinity", "secret"]) {
    const p = await page({ fetcher: (url) => url.endsWith("map.png") ? response(null, 200,
      { "X-Nav-Map-Status": "ready", "Content-Type": "image/png", "X-Nav-Map-Valid-For-Ms": lifetime }) : undefined });
    assert.equal(p.element("map").hidden, true);
  }
});

test("missing, stale, inactive, non-N16 and missing navigation inputs remain distinct", async () => {
  for (const [pipeline_status, expected] of [
    ["model_status_missing", /Model status unavailable/], ["model_status_stale", /Model status expired/],
    ["model_inactive", /model inactive/], ["unsupported_model", /does not support N16/],
    ["route_unavailable", /Complete route unavailable/], ["tbt_unavailable", /turn guidance unavailable/],
    ["map_not_yet_available", /Waiting for model map input/], ["context_expired", /guidance expired/],
    ["provenance_unverified", /Current source and route unverified/],
  ]) {
    const p = await page({ state: { pipeline_status } });
    assert.match(p.element("pipelineStatus").textContent, expected);
    assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  }
});

test("untrusted status and header reasons cannot expose tokens or prototype properties", async () => {
  for (const reason of ["sk.secret", "__proto__", "toString", "constructor"]) {
    const p = await page({ state: { pipeline_status: reason, reason: "access_token=sk.secret" },
      fetcher: (url) => url.endsWith("map.png") ? response(null, 204, { "X-Nav-Map-Status": reason }) : undefined });
    assert.equal(p.element("pipelineStatus").textContent, "Navigation model input unverified");
    assert.equal(p.element("mapStatus").textContent, "Map preview unavailable");
  }
});

test("visible polling refreshes status and demand without overlap, hides stale readiness on suspension", async () => {
  let pending;
  const p = await page({ state: ready, fetcher: (url) => url.endsWith("status") ? pending?.promise : undefined });
  pending = deferred();
  const poll = [...p.timers].find(([, { delay }]) => delay === 1000);
  p.timers.delete(poll[0]);
  const refresh = poll[1].fn();
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "true", "the last answer stays while the next is asked for");
  assert.equal(polls(p).length, 0, "do not schedule while a request is pending");
  p.document.hidden = true;
  p.document.fire("visibilitychange");
  pending.resolve(response({ ...initial, ...ready }));
  await refresh;
  assert.equal(p.timers.size, 0);
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
  pending = undefined;
  p.document.hidden = false;
  p.document.fire("visibilitychange");
  await settle();
  assert.equal(polls(p).length, 1);
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "true");
  p.window.fire("pagehide");
  assert.equal(p.timers.size, 0);
  assert.equal(p.element("pipelineStatus").attributes["data-ready"], "false");
});

test("unavailable storage does not prevent localization or loading", async () => {
  const p = await page({ language: "ko", storageThrows: true });
  assert.match(p.element("pipelineStatus").textContent, /모델 상태 없음/);
  assert.match(p.element("sourceLabel").textContent, /설정된/);
  assert.equal(p.document.documentElement.lang, "ko");
});

test("the main-page link dispatches through the existing settings group, without any source writes", async () => {
  {
    const target = "source", group = "SPEED", calls = [], window = new Element();
    Object.assign(window, {
      location: { search: `?navigation_settings=${target}` }, __CARROT_WEB_HAS_BOOTSTRAPPED_PAGE: true,
      loadSettings: async () => calls.push("load"), showPage: (name) => calls.push(name),
      switchSettingTab: async (name) => calls.push(name),
      activateSettingGroup: async (name) => calls.push(name), focusSettingItem: (name) => calls.push(name),
      showAppToast: () => assert.fail("unexpected settings failure"),
    });
    window.findSettingItemByName = (name) => {
      assert.equal(name, "CarrotNaviSource");
      assert.ok(calls.includes("load"), "resolve the rendered group only after settings load");
      return { group };
    };
    vm.runInNewContext(source, {
      document: { readyState: "complete", getElementById: () => null },
      window, URLSearchParams,
      history: { replaceState: (state, _, url) => {
        assert.equal(state.page, "setting");
        assert.equal(state.screen, "items");
        calls.push([state.group, url]);
      } },
      fetch: () => assert.fail("settings navigation must not call the navigation APIs"),
    });
    await settle();
    assert.deepEqual(calls.slice(0, 4), ["setting", "load", "carrot", group]);
    assert.deepEqual(calls.at(-1), [group, "/"]);
    assert.ok(calls.includes("CarrotNaviSource"));
  }
});

test("source group resolution waits for the loaded catalog and uses its renamed group in history", async () => {
  const loaded = deferred(), activated = deferred(), calls = [], routes = [], window = new Element();
  let entry = null;
  Object.assign(window, {
    location: { search: "?navigation_settings=source" }, __CARROT_WEB_HAS_BOOTSTRAPPED_PAGE: true,
    showPage: () => {}, loadSettings: () => loaded.promise,
    findSettingItemByName: (name) => { calls.push(name); return entry; },
    switchSettingTab: async () => {},
    activateSettingGroup: (group) => { calls.push(group); return activated.promise; },
    focusSettingItem: (name) => calls.push(`focus:${name}`),
    showAppToast: () => assert.fail("unexpected settings failure"),
  });
  vm.runInNewContext(source, {
    document: { readyState: "complete", getElementById: () => null }, window, URLSearchParams,
    history: { replaceState: (state, _, url) => routes.push({ ...state, url }) },
  });
  await settle();
  assert.deepEqual(calls, []);
  entry = { group: "flattened-navigation-group" };
  loaded.resolve();
  await settle();
  assert.deepEqual(calls, ["CarrotNaviSource", entry.group]);
  assert.deepEqual(routes, [], "history must not point to an unrendered group");
  activated.resolve();
  await settle();
  assert.deepEqual(calls, ["CarrotNaviSource", entry.group, "focus:CarrotNaviSource"]);
  assert.deepEqual(routes, [{ page: "setting", screen: "items", group: entry.group, url: "/" }]);
  assert.doesNotMatch(source, /SPEED_CAMERA/);
});

test("missing source setting reports an explicit error without opening an empty group or rewriting history", async () => {
  for (const entry of [null, {}, { group: "" }, { group: " " }]) {
    const errors = [], window = new Element();
    Object.assign(window, {
      location: { search: "?navigation_settings=source" }, __CARROT_WEB_HAS_BOOTSTRAPPED_PAGE: true,
      showPage: () => {}, loadSettings: async () => {}, findSettingItemByName: () => entry,
      switchSettingTab: () => assert.fail("must not navigate to an absent setting"),
      activateSettingGroup: () => assert.fail("must not activate an empty group"),
      focusSettingItem: () => assert.fail("must not focus an absent setting"),
      showAppToast: (message, options) => errors.push({ message, tone: options.tone }),
    });
    vm.runInNewContext(source, {
      document: { readyState: "complete", getElementById: () => null }, window, URLSearchParams,
      history: { replaceState: () => assert.fail("must preserve existing history on failure") },
    });
    await settle();
    assert.equal(errors.length, 1);
    assert.match(errors[0].message, /CarrotNaviSource.*unavailable/);
    assert.equal(errors[0].tone, "error");
    window.fire("carrot:pagechange");
    await settle();
    assert.equal(errors.length, 1);
  }
});

test("settings entry waits for DOM, app bootstrap and callable globals, then runs once", async () => {
  const calls = [], window = new Element();
  const document = { readyState: "loading", getElementById: () => null };
  Object.assign(window, {
    location: { search: "?navigation_settings=source" }, __CARROT_WEB_HAS_BOOTSTRAPPED_PAGE: false,
    showPage: () => calls.push("show"), loadSettings: async () => calls.push("load"),
    switchSettingTab: async () => {}, activateSettingGroup: async () => calls.push("activate"),
    findSettingItemByName: () => ({ group: "SPEED" }),
  });
  vm.runInNewContext(source, { document, window, URLSearchParams, history: { replaceState() {} } });
  await settle();
  assert.deepEqual(calls, []);
  document.readyState = "interactive";
  window.fire("DOMContentLoaded");
  await settle();
  assert.deepEqual(calls, []);
  window.fire("carrot:pagechange");
  window.__CARROT_WEB_HAS_BOOTSTRAPPED_PAGE = true;
  await settle();
  assert.deepEqual(calls, [], "missing focusSettingItem must not invoke partial settings UI");
  window.focusSettingItem = () => calls.push("focus");
  window.fire("carrot:pagechange");
  await settle();
  assert.deepEqual(calls, ["show", "load", "activate", "focus"]);
  window.fire("carrot:pagechange");
  await settle();
  assert.equal(calls.length, 4);
});

test("unrelated or prototype-shaped settings targets do nothing on the main page", async () => {
  for (const target of ["", "toString", "__proto__", "unknown", "mapbox"]) {
    const window = new Element();
    window.location = { search: `?navigation_settings=${target}` };
    vm.runInNewContext(source, { document: { getElementById: () => null }, window, URLSearchParams });
    await settle();
    assert.equal(window.events.size, 0);
  }
});

test("HTML uses accessible responsive controls, existing assets and settings entry points", () => {
  assert.match(index, /id="toolsNavigation"[^>]*href="\/navigation"/);
  assert.match(index, /src="\/js\/pages\/navigation_map.js"/);
  assert.match(html, /href="\/\?navigation_settings=source"/);
  assert.match(html, /aria-live="polite"/);
  assert.match(html, /aspect-ratio: 1/);
  assert.doesNotMatch(source, /innerHTML|setInterval|console\./);
  assert.doesNotMatch(html + source, /mapbox/i);
  assert.match(html, /openstreetmap.org\/copyright/);
  assert.doesNotMatch(html + source, /Model input unavailable|모델 입력 없음|Web page|Delivered/);
});
