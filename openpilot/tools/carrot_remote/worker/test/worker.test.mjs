import assert from "node:assert/strict";
import test from "node:test";

import { Registry, handle, sameHex, sha256Hex } from "../src/index.js";

const DONGLE = "3e07889d79b48064";
const SECRET = "a".repeat(64);
const T0 = Date.parse("2026-11-29T00:00:00Z");

// Durable Object storage stand-in: transactional enough for one-at-a-time tests, plus a serializing
// blockConcurrencyWhile like the real runtime.
function fakeCtx() {
  const m = new Map();
  let chain = Promise.resolve();
  return {
    m,
    storage: {
      async get(k) {
        return m.has(k) ? structuredClone(m.get(k)) : undefined;
      },
      async put(k, v) {
        if (typeof k === "object") for (const [kk, vv] of Object.entries(k)) m.set(kk, structuredClone(vv));
        else m.set(k, structuredClone(v));
      },
      async delete(k) {
        return m.delete(k);
      },
      async list({ prefix = "" } = {}) {
        return new Map([...m.keys()].filter((k) => k.startsWith(prefix)).sort().map((k) => [k, structuredClone(m.get(k))]));
      },
    },
    blockConcurrencyWhile(fn) {
      const run = chain.then(fn, fn);
      chain = run.catch(() => {});
      return run;
    },
  };
}

function env(extra = {}) {
  return { ACCOUNT_ID: "acc", ZONE_ID: "zone", ZONE_NAME: "hyuklee.cc", CF_API_TOKEN: "tok", ...extra };
}

// Minimal Cloudflare API fake: tunnels by name, records by name.
function fakeCf({ failAt, delayMs = 0 } = {}) {
  const state = { tunnels: [], dns: [], calls: [] };
  let n = 0;
  const ok = (result) => new Response(JSON.stringify({ success: true, result }), { status: 200 });
  const fail = () => new Response(JSON.stringify({ success: false, errors: [{ code: 1, message: "boom" }] }), { status: 500 });
  async function fetchImpl(url, init) {
    if (delayMs) await new Promise((r) => setTimeout(r, delayMs));
    const u = new URL(url);
    assert.equal(u.origin, "https://api.cloudflare.com");
    assert.equal(init.redirect, "manual");
    const path = u.pathname.replace("/client/v4", "");
    const method = init.method;
    const body = init.body ? JSON.parse(init.body) : undefined;
    state.calls.push(`${method} ${path}`);
    assert.equal(init.headers.authorization, "Bearer tok");
    let step = "";
    if (method === "GET" && path === "/accounts/acc/cfd_tunnel") step = "find_tunnel";
    else if (method === "POST" && path === "/accounts/acc/cfd_tunnel") step = "create_tunnel";
    else if (method === "GET" && path === "/zones/zone/dns_records") step = "find_dns";
    else if (method === "POST" && path === "/zones/zone/dns_records") step = "create_dns";
    else if (method === "PATCH" && path.startsWith("/zones/zone/dns_records/")) step = "update_dns";
    else if (method === "DELETE" && path.startsWith("/zones/zone/dns_records/")) step = "delete_dns";
    else if (method === "GET" && path.endsWith("/token")) step = "get_token";
    if (failAt && failAt === step) {
      failAt = null;
      return fail();
    }
    switch (step) {
      case "find_tunnel":
        return ok(state.tunnels.filter((t) => t.name === u.searchParams.get("name")));
      case "create_tunnel": {
        assert.equal(body.config_src, "local", "tunnels are locally managed");
        const t = { id: `tid${++n}`, name: body.name, config_src: body.config_src, created_at: new Date(T0 + n).toISOString() };
        state.tunnels.push(t);
        return ok(t);
      }
      case "find_dns":
        return ok(state.dns.filter((r) => r.name === u.searchParams.get("name")));
      case "create_dns": {
        const r = { id: `r${++n}`, ...body };
        state.dns.push(r);
        return ok(r);
      }
      case "update_dns": {
        const r = state.dns.find((x) => x.id === path.split("/").pop());
        Object.assign(r, body);
        return ok(r);
      }
      case "delete_dns": {
        const id = path.split("/").pop();
        state.dns = state.dns.filter((x) => x.id !== id);
        return ok({ id });
      }
      case "get_token":
        return ok(`token-for-${path.split("/")[4]}`);
      default:
        return new Response("{}", { status: 404 });
    }
  }
  return { state, fetchImpl };
}

function setup({ cf = fakeCf(), envExtra = {} } = {}) {
  const e = env(envExtra);
  const ctx = fakeCtx();
  const reg = new Registry(ctx, e, cf.fetchImpl);
  return { e, ctx, reg, cf };
}

function registerReq(body, headers = {}) {
  return new Request("https://hyuklee.cc/api/v1/register", {
    method: "POST",
    headers: { "content-type": "application/json", "cf-connecting-ip": "1.2.3.4", ...headers },
    body: typeof body === "string" ? body : JSON.stringify(body),
  });
}

async function reg(s, body = { dongle_id: DONGLE, secret: SECRET }, headers = {}, now = T0) {
  return handle(registerReq(body, headers), s.e, { registry: s.reg, now: () => now });
}

test("first registration creates a locally managed tunnel and CNAME and returns the token", async () => {
  const s = setup();
  const res = await reg(s);
  assert.equal(res.status, 200);
  const body = await res.json();
  assert.equal(body.hostname, `${DONGLE}.hyuklee.cc`);
  assert.equal(body.tunnel_token, "token-for-tid1");
  assert.equal(s.cf.state.tunnels.length, 1);
  const op = s.ctx.m.get(`dev:${DONGLE}`).op;
  assert.match(op, /^[0-9a-f]{12}$/);
  assert.equal(s.cf.state.tunnels[0].name, `carrot-${DONGLE}-${op}`);
  assert.ok(!s.cf.state.calls.some((c) => c.includes("/configurations")), "no remote ingress is ever written");
  assert.equal(s.cf.state.dns.length, 1);
  assert.equal(s.cf.state.dns[0].content, "tid1.cfargotunnel.com");
  assert.equal(s.cf.state.dns[0].proxied, true);
  const rec = s.ctx.m.get(`dev:${DONGLE}`);
  assert.equal(rec.state, "ready");
  assert.equal(rec.secret_sha256, await sha256Hex(SECRET));
  assert.ok(!JSON.stringify([...s.ctx.m]).includes(SECRET), "raw secret is never stored");
});

test("same secret gets the token again without changes; another secret is refused before any API call", async () => {
  const s = setup();
  await reg(s);
  const calls = s.cf.state.calls.length;
  const again = await reg(s);
  assert.equal(again.status, 200);
  assert.equal((await again.json()).tunnel_token, "token-for-tid1");
  assert.deepEqual(s.cf.state.calls.slice(calls), ["GET /accounts/acc/cfd_tunnel/tid1/token"]);
  const before = s.cf.state.calls.length;
  const other = await reg(s, { dongle_id: DONGLE, secret: "b".repeat(64) });
  assert.equal(other.status, 403);
  assert.equal((await other.json()).error, "dongle_taken");
  assert.equal(s.cf.state.calls.length, before);
});

test("concurrent first registrations with different secrets end with exactly one owner", async () => {
  const s = setup({ cf: fakeCf({ delayMs: 5 }) });
  const secrets = Array.from({ length: 10 }, (_, i) => String(i).repeat(64).slice(0, 64));
  const results = await Promise.all(secrets.map((secret) => reg(s, { dongle_id: DONGLE, secret })));
  const statuses = results.map((r) => r.status);
  assert.equal(statuses.filter((x) => x === 200).length, 1);
  assert.equal(statuses.filter((x) => x === 403).length, 9);
  assert.equal(s.cf.state.tunnels.length, 1);
  assert.equal(s.cf.state.dns.length, 1);
});

test("a partial failure resumes on retry without a second tunnel", async () => {
  const s = setup({ cf: fakeCf({ failAt: "create_dns" }) });
  const first = await reg(s);
  assert.equal(first.status, 502);
  assert.equal((await first.json()).step, "create_dns");
  assert.equal(s.ctx.m.get(`dev:${DONGLE}`).tunnel_id, "tid1");
  const retry = await reg(s);
  assert.equal(retry.status, 200);
  assert.equal(s.cf.state.tunnels.length, 1);
  assert.equal(s.cf.state.dns.length, 1);
});

test("a crash after creating the tunnel adopts exactly this operation's tunnel; others are never adopted", async () => {
  const s = setup();
  s.ctx.m.set(`dev:${DONGLE}`, { secret_sha256: await sha256Hex(SECRET), created: T0, state: "claimed", op: "abcdef012345" });
  s.cf.state.tunnels.push({ id: "crashed", name: `carrot-${DONGLE}-abcdef012345`, config_src: "local" });
  assert.equal((await reg(s)).status, 200);
  assert.equal(s.cf.state.tunnels.length, 1, "no second tunnel");
  assert.equal(s.cf.state.dns[0].content, "crashed.cfargotunnel.com");

  // A tunnel that already existed (any age, any naming of this dongle) is not this operation's: never handed out.
  const s2 = setup();
  s2.cf.state.tunnels.push({ id: "other", name: `carrot-${DONGLE}`, remote_config: true, created_at: new Date(T0 - 30000).toISOString() });
  const res = await reg(s2);
  assert.equal(res.status, 200);
  assert.notEqual((await res.json()).tunnel_token, "token-for-other");
  assert.equal(s2.cf.state.tunnels.length, 2);

  // The operation's own name but remotely managed (current config_src, or no field at all): refused.
  for (const fields of [{ config_src: "cloudflare" }, {}, { config_src: "cloudflare", remote_config: false }]) {
    const sx = setup();
    sx.ctx.m.set(`dev:${DONGLE}`, { secret_sha256: await sha256Hex(SECRET), created: T0, state: "claimed", op: "abcdef012345" });
    sx.cf.state.tunnels.push({ id: "managed", name: `carrot-${DONGLE}-abcdef012345`, ...fields });
    const rx = await reg(sx);
    assert.equal(rx.status, 409, JSON.stringify(fields));
  }
  const sl = setup();
  sl.ctx.m.set(`dev:${DONGLE}`, { secret_sha256: await sha256Hex(SECRET), created: T0, state: "claimed", op: "abcdef012345" });
  sl.cf.state.tunnels.push({ id: "local", name: `carrot-${DONGLE}-abcdef012345`, config_src: "local" });
  assert.equal((await reg(sl)).status, 200, "config_src local is adopted");

  // The operation's own name but remotely managed: refused.
  const s3 = setup();
  s3.ctx.m.set(`dev:${DONGLE}`, { secret_sha256: await sha256Hex(SECRET), created: T0, state: "claimed", op: "abcdef012345" });
  s3.cf.state.tunnels.push({ id: "managed", name: `carrot-${DONGLE}-abcdef012345`, remote_config: true });
  const r3 = await reg(s3);
  assert.equal(r3.status, 409);
  assert.equal((await r3.json()).step, "foreign_tunnel");
});

test("an existing DNS record pointing elsewhere is never overwritten", async () => {
  const s = setup();
  s.cf.state.dns.push({ id: "x", type: "A", name: `${DONGLE}.hyuklee.cc`, content: "203.0.113.9", proxied: true });
  const res = await reg(s);
  assert.equal(res.status, 409);
  assert.equal((await res.json()).step, "dns_conflict");
  assert.equal(s.cf.state.dns[0].content, "203.0.113.9");
});

test("bad input is rejected before any registry or Cloudflare call", async () => {
  const s = setup();
  for (const body of [
    { dongle_id: "xyz", secret: SECRET },
    { dongle_id: DONGLE.toUpperCase(), secret: SECRET },
    { dongle_id: DONGLE, secret: "short" },
    { dongle_id: DONGLE, secret: SECRET, hostname: "evil.example.com" },
    { dongle_id: "../../etc/passwd", secret: SECRET },
    [DONGLE, SECRET],
    "not json",
  ]) {
    const res = await reg(s, body);
    assert.equal(res.status, 400, JSON.stringify(body));
  }
  const textPlain = await handle(new Request("https://hyuklee.cc/api/v1/register", {
    method: "POST", headers: { "content-type": "text/plain" }, body: JSON.stringify({ dongle_id: DONGLE, secret: SECRET }),
  }), s.e, { registry: s.reg });
  assert.equal(textPlain.status, 400);
  const big = await reg(s, { dongle_id: DONGLE, secret: SECRET, pad: "x".repeat(2000) });
  assert.equal(big.status, 413);
  assert.equal((await handle(new Request("https://hyuklee.cc/api/v1/register"), s.e, { registry: s.reg })).status, 405);
  assert.equal(s.cf.state.calls.length, 0);
  assert.equal(s.ctx.m.size, 0);
});

test("daily, per-IP and total caps stop new devices but not known ones", async () => {
  const d = (i) => `${"0".repeat(15)}${i}`;
  const s = setup({ envExtra: { MAX_NEW_PER_DAY: "2", MAX_NEW_PER_IP_DAY: "5", MAX_DEVICES: "10" } });
  assert.equal((await reg(s, { dongle_id: d(1), secret: SECRET })).status, 200);
  assert.equal((await reg(s, { dongle_id: d(2), secret: SECRET })).status, 200);
  assert.equal((await reg(s, { dongle_id: d(3), secret: SECRET })).status, 429);
  assert.equal((await reg(s, { dongle_id: d(1), secret: SECRET })).status, 200, "a known device still gets its token");
  assert.equal((await reg(s, { dongle_id: d(3), secret: SECRET }, {}, T0 + 86400000)).status, 200, "next UTC day");

  const ip = setup({ envExtra: { MAX_NEW_PER_IP_DAY: "1" } });
  assert.equal((await reg(ip, { dongle_id: d(4), secret: SECRET })).status, 200);
  assert.equal((await reg(ip, { dongle_id: d(5), secret: SECRET })).status, 429);
  assert.equal((await reg(ip, { dongle_id: d(5), secret: SECRET }, { "cf-connecting-ip": "5.6.7.8" })).status, 200);

  const full = setup({ envExtra: { MAX_DEVICES: "1" } });
  assert.equal((await reg(full, { dongle_id: d(6), secret: SECRET })).status, 200);
  assert.equal((await reg(full, { dongle_id: d(7), secret: SECRET })).status, 503);
});

test("/<dongle> redirects only for ready devices; landing page and 404s", async () => {
  const s = setup();
  const deps = { registry: s.reg };
  assert.equal((await handle(new Request(`https://hyuklee.cc/${DONGLE}`), s.e, deps)).status, 404);
  await reg(s);
  const res = await handle(new Request(`https://hyuklee.cc/${DONGLE}/`), s.e, deps);
  assert.equal(res.status, 302);
  assert.equal(res.headers.get("location"), `https://${DONGLE}.hyuklee.cc/`);
  assert.equal((await handle(new Request(`https://hyuklee.cc/${DONGLE}/x`), s.e, deps)).status, 404);
  assert.equal((await handle(new Request(`https://hyuklee.cc/${DONGLE.toUpperCase()}`), s.e, deps)).status, 404);
  assert.equal((await handle(new Request("https://hyuklee.cc/"), s.e, deps)).status, 200);
  assert.equal((await handle(new Request("https://hyuklee.cc/evil"), s.e, deps)).status, 404);
  assert.equal((await handle(new Request("https://hyuklee.cc/", { method: "POST" }), s.e, deps)).status, 405);
});

test("the Durable Object fetch interface carries register and lookup", async () => {
  const s = setup();
  const r = await s.reg.fetch(new Request("https://registry/register", {
    method: "POST", body: JSON.stringify({ dongle: DONGLE, secretHash: await sha256Hex(SECRET), ip: "1.1.1.1", now: T0 }),
  }));
  assert.equal((await r.json()).status, 200);
  const l = await s.reg.fetch(new Request("https://registry/lookup", { method: "POST", body: JSON.stringify({ dongle: DONGLE }) }));
  assert.deepEqual(await l.json(), { ready: true });
});

test("sameHex compares exactly", () => {
  assert.equal(sameHex("ab", "ab"), true);
  assert.equal(sameHex("ab", "ac"), false);
  assert.equal(sameHex("ab", "abc"), false);
  assert.equal(sameHex(undefined, "ab"), false);
});

const ask = async (s, path, body = {}) => (await s.reg.fetch(new Request(`https://registry${path}`, { method: "POST", body: JSON.stringify(body) }))).json();

test("a ban closes the address and refuses registration; lifting it brings the same tunnel back", async () => {
  const s = setup();
  assert.equal((await reg(s)).status, 200);
  const tunnel = s.cf.state.tunnels[0].id;
  s.cf.state.dns.push({ id: "other", type: "TXT", name: `${DONGLE}.hyuklee.cc`, content: "kept" });
  assert.deepEqual(await ask(s, "/ban", { dongle: DONGLE, banned: true, now: T0 + 1 }), { status: 200, body: { ok: true } });
  assert.deepEqual(s.cf.state.dns.map((r) => r.id), ["other"], "only the record of this registration goes");
  assert.equal(s.cf.state.tunnels.length, 1, "the tunnel stays");
  assert.deepEqual(await ask(s, "/lookup", { dongle: DONGLE }), { ready: false });
  assert.deepEqual(await ask(s, "/list"), { devices: [{ id: DONGLE, created: T0, ready: true }], bans: [DONGLE] });
  const refused = await reg(s);
  assert.equal(refused.status, 403);
  assert.deepEqual(await refused.json(), { error: "device_banned" });

  s.cf.state.dns = [];
  assert.equal((await ask(s, "/ban", { dongle: DONGLE, banned: false, now: T0 + 2 })).status, 200);
  assert.deepEqual(s.cf.state.dns.map((r) => r.content), [`${tunnel}.cfargotunnel.com`]);
  assert.deepEqual(await ask(s, "/lookup", { dongle: DONGLE }), { ready: true });
  assert.equal((await reg(s)).status, 200);
});

test("a device that never registered can be banned, and a failed Cloudflare call leaves it banned", async () => {
  const s = setup();
  assert.equal((await ask(s, "/ban", { dongle: DONGLE, banned: true, now: T0 })).status, 200);
  assert.equal((await reg(s)).status, 403);
  assert.deepEqual(s.cf.state.calls, []);
  const f = setup({ cf: fakeCf({ failAt: "find_dns" }) });
  f.ctx.m.set(`dev:${DONGLE}`, { state: "ready", tunnel_id: "tid1", created: T0 });
  assert.deepEqual(await ask(f, "/ban", { dongle: DONGLE, banned: true, now: T0 }), { status: 502, body: { error: "address_failed", step: "find_dns" } });
  assert.deepEqual((await ask(f, "/list")).bans, [DONGLE]);
  for (const body of [{ dongle: "x", banned: true }, { dongle: DONGLE, banned: "yes" }]) assert.equal((await ask(s, "/ban", body)).status, 400);
});

test("the list and the ban are not public routes", async () => {
  const s = setup();
  for (const path of ["/list", "/ban", "/api/v1/ban", "/api/v1/list"]) {
    for (const method of ["GET", "POST"]) {
      const res = await handle(new Request(`https://hyuklee.cc${path}`, { method, ...(method === "POST" ? { body: "{}" } : {}) }), s.e, { registry: { lookup: async () => ({ ready: false }) } });
      assert.ok([404, 405].includes(res.status), `${method} ${path}: ${res.status}`);
    }
  }
});
