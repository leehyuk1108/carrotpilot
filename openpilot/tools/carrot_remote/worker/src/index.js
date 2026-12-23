// carrot-remote: hands each comma its own Cloudflare Tunnel on <dongle_id>.<ZONE_NAME>.
// Device traffic goes edge -> tunnel -> device and never runs this Worker; only registration and the short
// /<dongle_id> redirect do. Ownership and counters live in one SQLite-backed Durable Object, so two registrations
// for the same dongle (or the last slot of the day) are decided one at a time. Tunnels are locally managed: the
// device's own config file names the only origin (127.0.0.1:7001), so this account cannot repoint it.
// See docs/carrot_remote_access_20261129.md.

import { accessIdentity } from "./access.js";
import { ICON_180, ICON_192, ICON_512 } from "./icons.js";
import { MANIFEST, SERVICE_WORKER, adminPage, htmlPage, notifyPage } from "./pages.js";
import { loadOrCreateVapid, sendPush, validSubscription } from "./push.js";

const API = "https://api.cloudflare.com/client/v4";
const PUSH_SUBJECT = "https://hyuklee.cc";
const PUSH_BATCH = 40;  // stays under the free plan's 50 subrequests per invocation
const MAX_ANNOUNCEMENTS = 20;
const MAX_PUSH_ROUNDS = 3;
const DONGLE_RE = /^[0-9a-f]{16}$/;
const SECRET_RE = /^[0-9a-f]{64}$/;
const MAX_BODY = 1024;

export class CfError extends Error {
  constructor(step, status, errors) {
    super(`${step} failed (${status}): ${JSON.stringify(errors || []).slice(0, 300)}`);
    this.step = step;
  }
}

class Conflict extends Error {
  constructor(step) {
    super(step);
    this.step = step;
  }
}

function json(body, status = 200, extra = {}) {
  return new Response(JSON.stringify(body), {
    status,
    headers: { "content-type": "application/json; charset=utf-8", "cache-control": "no-store", ...extra },
  });
}

function page(title, body, status = 200) {
  const html = `<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta name="robots" content="noindex"><title>${title}</title><style>body{font:16px/1.6 system-ui,sans-serif;max-width:34rem;margin:3rem auto;padding:0 1rem;color:#222;background:#fafafa}code{background:#eee;padding:.1rem .3rem;border-radius:4px}</style></head><body>${body}</body></html>`;
  return new Response(html, {
    status,
    headers: { "content-type": "text/html; charset=utf-8", "cache-control": "no-store", "x-frame-options": "DENY" },
  });
}

const LANDING_HTML = ["HL파일럿 원격 접속",
  "<h1>HL파일럿 원격 접속</h1><p>기기 주소는 <code>https://&lt;동글아이디&gt;.hyuklee.cc</code> 또는 <code>hyuklee.cc/&lt;동글아이디&gt;</code>입니다.</p><p>원격 접속은 기기와 같은 망에서 당근웹을 열고 설정 › 기기 › 원격 접속에서 켭니다.</p>"];
const NOT_FOUND_HTML = ["찾을 수 없음", "<h1>등록된 기기가 없습니다</h1><p>주소의 동글아이디를 확인하세요. 기기에서 원격 접속을 켜야 이 주소가 생깁니다.</p>"];

function hex(buf) {
  return [...new Uint8Array(buf)].map((b) => b.toString(16).padStart(2, "0")).join("");
}

export async function sha256Hex(text) {
  return hex(await crypto.subtle.digest("SHA-256", new TextEncoder().encode(text)));
}

export function sameHex(a, b) {
  if (typeof a !== "string" || typeof b !== "string" || a.length !== b.length) return false;
  let diff = 0;
  for (let i = 0; i < a.length; i++) diff |= a.charCodeAt(i) ^ b.charCodeAt(i);
  return diff === 0;
}

function utcDay(now) {
  return new Date(now).toISOString().slice(0, 10);
}

function intVar(env, name, fallback) {
  const v = Number.parseInt(env[name] ?? "", 10);
  return Number.isFinite(v) && v > 0 ? v : fallback;
}

function makeApi(env, fetchImpl) {
  return async function api(step, method, path, body) {
    const res = await fetchImpl(`${API}${path}`, {
      method,
      redirect: "manual",
      headers: { authorization: `Bearer ${env.CF_API_TOKEN}`, "content-type": "application/json" },
      body: body === undefined ? undefined : JSON.stringify(body),
    });
    let data = null;
    try {
      const text = await res.text();
      if (text.length > 1_000_000) throw new Error("too large");
      data = JSON.parse(text);
    } catch {
      data = null;
    }
    if (res.status < 200 || res.status >= 300 || !data || data.success !== true || !("result" in data)) {
      throw new CfError(step, res.status, data && data.errors);
    }
    return data.result;
  };
}

// The tunnel name carries this binding's own operation id, so a retry after a crash finds exactly the tunnel this
// registration created and nothing else: a pre-existing or foreign tunnel never has that name.
async function findOrCreateTunnel(api, env, dongle, rec) {
  const acc = env.ACCOUNT_ID;
  if (rec.tunnel_id) return rec.tunnel_id;
  const name = `carrot-${dongle}-${rec.op}`;
  const found = await api("find_tunnel", "GET", `/accounts/${acc}/cfd_tunnel?name=${name}&is_deleted=false`);
  if (Array.isArray(found) && found.length > 1) throw new Conflict("duplicate_tunnels");
  if (Array.isArray(found) && found.length === 1) {
    // Only a tunnel that is explicitly locally managed: config_src "local", or (older answers without config_src)
    // remote_config explicitly false. Anything else could take its ingress from the account.
    const t = found[0];
    const local = t.config_src === "local" || (t.config_src === undefined && t.remote_config === false);
    if (!local || t.name !== name) throw new Conflict("foreign_tunnel");
    return found[0].id;
  }
  const created = await api("create_tunnel", "POST", `/accounts/${acc}/cfd_tunnel`, { name, config_src: "local" });
  if (!created || typeof created.id !== "string") throw new CfError("create_tunnel", 200, []);
  return created.id;
}

async function ensureDns(api, env, tunnelId, hostname) {
  const zone = env.ZONE_ID;
  const target = `${tunnelId}.cfargotunnel.com`;
  const records = await api("find_dns", "GET", `/zones/${zone}/dns_records?name=${hostname}`);
  if (Array.isArray(records) && records.length > 0) {
    const ours = records.length === 1 && records[0].type === "CNAME" && records[0].content === target;
    if (!ours) throw new Conflict("dns_conflict");
    if (records[0].proxied !== true) {
      await api("update_dns", "PATCH", `/zones/${zone}/dns_records/${records[0].id}`, { proxied: true });
    }
    return;
  }
  await api("create_dns", "POST", `/zones/${zone}/dns_records`, {
    type: "CNAME", name: hostname, content: target, proxied: true, comment: "carrot-remote",
  });
}

// Closes a device's address without touching its tunnel, so lifting the ban only has to put the record back.
// Only the record this registration made is removed.
async function dropDns(api, env, tunnelId, hostname) {
  const zone = env.ZONE_ID;
  const records = await api("find_dns", "GET", `/zones/${zone}/dns_records?name=${hostname}`);
  for (const r of Array.isArray(records) ? records : []) {
    if (r.type === "CNAME" && r.content === `${tunnelId}.cfargotunnel.com`) {
      await api("delete_dns", "DELETE", `/zones/${zone}/dns_records/${r.id}`);
    }
  }
}

// All registry state, behind one Durable Object instance ("global"). Its storage calls are transactional and the
// whole registration runs inside blockConcurrencyWhile, so requests are handled strictly one after another.
export class Registry {
  constructor(ctx, env, fetchImpl) {
    this.ctx = ctx;
    this.env = env;
    this.fetchImpl = fetchImpl || ((...args) => fetch(...args));
  }

  async fetch(request) {
    const url = new URL(request.url);
    const body = await request.json();
    if (url.pathname === "/lookup") return Response.json(await this.lookup(body.dongle));
    if (url.pathname === "/register") {
      return Response.json(await this.register(body.dongle, body.secretHash, body.ip, body.now));
    }
    // Only the operator's dashboard Worker (dash.hyuklee.cc) reaches these two, through its own binding to this class.
    if (url.pathname === "/list") return Response.json(await this.list());
    if (url.pathname === "/ban") return Response.json(await this.ban(body.dongle, body.banned, body.now));
    return new Response("not found", { status: 404 });
  }

  async lookup(dongle) {
    const rec = await this.ctx.storage.get(`dev:${dongle}`);
    return { ready: !!rec && rec.state === "ready" && !(await this.ctx.storage.get(`ban:${dongle}`)) };
  }

  async list() {
    const [devices, bans] = await Promise.all([this.ctx.storage.list({ prefix: "dev:" }), this.ctx.storage.list({ prefix: "ban:" })]);
    return {
      devices: [...devices].map(([key, rec]) => ({ id: key.slice(4), created: rec.created, ready: rec.state === "ready" })),
      bans: [...bans.keys()].map((key) => key.slice(4)),
    };
  }

  // The ban is written before the address is closed, so a failed Cloudflare call leaves the device banned and can be repeated.
  async ban(dongle, banned, now) {
    if (typeof dongle !== "string" || !DONGLE_RE.test(dongle) || typeof banned !== "boolean") return { status: 400, body: { error: "bad_request" } };
    return this.ctx.blockConcurrencyWhile(async () => {
      const storage = this.ctx.storage;
      if (banned) await storage.put(`ban:${dongle}`, now);
      else await storage.delete(`ban:${dongle}`);
      const rec = await storage.get(`dev:${dongle}`);
      if (!rec || !rec.tunnel_id) return { status: 200, body: { ok: true } };
      const api = makeApi(this.env, this.fetchImpl);
      const hostname = `${dongle}.${this.env.ZONE_NAME}`;
      try {
        if (banned) await dropDns(api, this.env, rec.tunnel_id, hostname);
        else if (rec.state === "ready") await ensureDns(api, this.env, rec.tunnel_id, hostname);
        return { status: 200, body: { ok: true } };
      } catch (err) {
        const step = err && err.step ? err.step : "internal";
        console.log(`ban ${dongle} failed at ${step}: ${err && err.message}`);
        return { status: 502, body: { error: "address_failed", step } };
      }
    });
  }

  async register(dongle, secretHash, ip, now) {
    return this.ctx.blockConcurrencyWhile(() => this._register(dongle, secretHash, ip, now));
  }

  async _register(dongle, secretHash, ip, now) {
    const env = this.env;
    const storage = this.ctx.storage;
    const key = `dev:${dongle}`;
    if (await storage.get(`ban:${dongle}`)) return { status: 403, body: { error: "device_banned" } };
    let rec = await storage.get(key);
    if (rec) {
      if (!sameHex(rec.secret_sha256, secretHash)) return { status: 403, body: { error: "dongle_taken" } };
    } else {
      const day = utcDay(now);
      const total = (await storage.get("meta:devices")) || 0;
      if (total >= intVar(env, "MAX_DEVICES", 150)) return { status: 503, body: { error: "full" } };
      const dayCount = (await storage.get(`day:${day}`)) || 0;
      if (dayCount >= intVar(env, "MAX_NEW_PER_DAY", 30)) return { status: 429, body: { error: "busy_today" } };
      const ipCount = (await storage.get(`ip:${day}:${ip}`)) || 0;
      if (ipCount >= intVar(env, "MAX_NEW_PER_IP_DAY", 5)) return { status: 429, body: { error: "busy_ip" } };
      const op = hex(crypto.getRandomValues(new Uint8Array(6)));
      rec = { secret_sha256: secretHash, created: now, state: "claimed", op };
      await storage.put({
        [key]: rec,
        "meta:devices": total + 1,
        [`day:${day}`]: dayCount + 1,
        [`ip:${day}:${ip}`]: ipCount + 1,
      });
    }

    const api = makeApi(env, this.fetchImpl);
    const hostname = `${dongle}.${env.ZONE_NAME}`;
    try {
      if (rec.state !== "ready") {
        const tunnelId = await findOrCreateTunnel(api, env, dongle, rec);
        if (rec.tunnel_id !== tunnelId) {
          rec = { ...rec, tunnel_id: tunnelId };
          await storage.put(key, rec);
        }
        await ensureDns(api, env, tunnelId, hostname);
        rec = { ...rec, state: "ready", ready_at: now };
        await storage.put(key, rec);
      }
      const token = await api("get_token", "GET", `/accounts/${env.ACCOUNT_ID}/cfd_tunnel/${rec.tunnel_id}/token`);
      if (typeof token !== "string" || !token) throw new CfError("get_token", 200, []);
      return { status: 200, body: { hostname, tunnel_token: token } };
    } catch (err) {
      const step = err && err.step ? err.step : "internal";
      console.log(`register ${dongle} failed at ${step}: ${err && err.message}`);
      if (err instanceof Conflict) return { status: 409, body: { error: "conflict", step } };
      return { status: 502, body: { error: "provision_failed", step } };
    }
  }
}

// Operator announcements and the phones subscribed to them, in their own Durable Object ("global").
export class Announcements {
  constructor(ctx, env, fetchImpl) {
    this.ctx = ctx;
    this.env = env;
    this.fetchImpl = fetchImpl || ((...args) => fetch(...args));
  }

  async fetch(request) {
    const url = new URL(request.url);
    const body = request.method === "POST" ? await request.json() : {};
    const routes = {
      "/vapid": () => this.vapid(),
      "/subscribe": () => this.subscribe(body.subscription, body.dongle, body.ip, body.now),
      "/unsubscribe": () => this.unsubscribe(body.endpoint),
      "/recent": () => this.recent(body.limit),
      "/latest": () => this.latest(),
      "/announce": () => this.announce(body.title, body.text, body.now, body.by),
      "/stats": () => this.stats(),
    };
    const fn = routes[url.pathname];
    return fn ? Response.json(await fn()) : new Response("not found", { status: 404 });
  }

  async vapid() {
    const v = await this.ctx.blockConcurrencyWhile(() => loadOrCreateVapid(this.ctx.storage));
    return { key: v.publicRaw };
  }

  async subscribe(sub, dongle, ip, now) {
    if (!validSubscription(sub)) return { status: 400, body: { error: "bad_subscription" } };
    return this.ctx.blockConcurrencyWhile(async () => {
      const storage = this.ctx.storage;
      const key = `sub:${await sha256Hex(sub.endpoint)}`;
      const existing = await storage.get(key);
      const record = { endpoint: sub.endpoint, created: existing ? existing.created : now };
      if (typeof dongle === "string" && DONGLE_RE.test(dongle)) record.dongle = dongle;
      if (existing) {
        await storage.put(key, record);
        return { status: 200, body: { ok: true } };
      }
      const day = utcDay(now);
      const total = (await storage.get("meta:subs")) || 0;
      if (total >= intVar(this.env, "MAX_SUBSCRIBERS", 2000)) return { status: 503, body: { error: "full" } };
      const ipCount = (await storage.get(`subip:${day}:${ip}`)) || 0;
      if (ipCount >= intVar(this.env, "MAX_SUBSCRIBE_PER_IP_DAY", 20)) return { status: 429, body: { error: "busy_ip" } };
      await storage.put({ [key]: record, "meta:subs": total + 1, [`subip:${day}:${ip}`]: ipCount + 1 });
      return { status: 200, body: { ok: true } };
    });
  }

  async unsubscribe(endpoint) {
    if (typeof endpoint !== "string" || endpoint.length > 1024) return { status: 400, body: { error: "bad_request" } };
    return this.ctx.blockConcurrencyWhile(async () => {
      await this._remove(`sub:${await sha256Hex(endpoint)}`);
      return { status: 200, body: { ok: true } };
    });
  }

  async _remove(key) {
    const storage = this.ctx.storage;
    if (await storage.get(key)) {
      await storage.delete(key);
      await storage.put("meta:subs", Math.max(((await storage.get("meta:subs")) || 1) - 1, 0));
    }
  }

  async recent(limit) {
    const ids = (await this.ctx.storage.get("ann:index")) || [];
    const n = Math.min(Math.max(Number.parseInt(limit, 10) || 10, 1), MAX_ANNOUNCEMENTS);
    const items = [];
    for (const id of ids.slice(0, n)) {
      const a = await this.ctx.storage.get(`ann:${id}`);
      if (a) items.push({ id, title: a.title, body: a.body, created: a.created });
    }
    return { status: 200, body: { items } };
  }

  async latest() {
    const ids = (await this.ctx.storage.get("ann:index")) || [];
    const a = ids.length ? await this.ctx.storage.get(`ann:${ids[0]}`) : null;
    if (!a) return { status: 404, body: { error: "none" } };
    return { status: 200, body: { id: ids[0], title: a.title, body: a.body, created: a.created } };
  }

  async announce(title, text, now, by) {
    if (typeof title !== "string" || typeof text !== "string") return { status: 400, body: { error: "bad_request" } };
    title = title.trim();
    text = text.trim();
    if (!title || !text || title.length > 80 || text.length > 1000) return { status: 400, body: { error: "bad_request" } };
    return this.ctx.blockConcurrencyWhile(async () => {
      const storage = this.ctx.storage;
      await loadOrCreateVapid(storage);
      const id = `${now.toString(36)}${hex(crypto.getRandomValues(new Uint8Array(3)))}`;
      const ids = (await storage.get("ann:index")) || [];
      const keep = [id, ...ids].slice(0, MAX_ANNOUNCEMENTS);
      await storage.put({ [`ann:${id}`]: { title, body: text, created: now, by }, "ann:index": keep, send: { ann: id, cursor: null } });
      for (const old of ids.slice(MAX_ANNOUNCEMENTS - 1)) await storage.delete(`ann:${old}`);
      await storage.setAlarm(now);
      return { status: 200, body: { ok: true, id, recipients: (await storage.get("meta:subs")) || 0 } };
    });
  }

  async stats() {
    const send = await this.ctx.storage.get("send");
    return { status: 200, body: { subscribers: (await this.ctx.storage.get("meta:subs")) || 0, sending: !!send } };
  }

  // One batch per alarm, so each run stays within the per-invocation subrequest limit. Runs under
  // blockConcurrencyWhile, so a new announcement cannot interleave with a batch and lose its send job. Pushes that
  // fail for a while (429, 5xx, network) are tried again up to MAX_PUSH_ROUNDS times, a minute or more apart.
  async alarm() {
    return this.ctx.blockConcurrencyWhile(() => this._alarm());
  }

  async _alarm() {
    const storage = this.ctx.storage;
    const job = await storage.get("send");
    if (!job) return;
    const vapid = await loadOrCreateVapid(storage);
    const failed = Array.isArray(job.failed) ? [...job.failed] : [];
    let keys;
    let next = { ...job };
    if (!job.pending) {
      const opts = { prefix: "sub:", limit: PUSH_BATCH };
      if (job.cursor) opts.startAfter = job.cursor;
      keys = [...(await storage.list(opts)).keys()];
      next.cursor = keys.length ? keys[keys.length - 1] : job.cursor;
      next.done_listing = keys.length < PUSH_BATCH;
    } else {
      keys = job.pending.slice(0, PUSH_BATCH);
      next.pending = job.pending.slice(PUSH_BATCH);
    }
    for (const key of keys) {
      const rec = await storage.get(key);
      if (!rec) continue;
      let outcome;
      try {
        outcome = await sendPush(this.fetchImpl, vapid, rec.endpoint, Date.now(), PUSH_SUBJECT);
      } catch {
        outcome = "retry";
      }
      if (outcome === "gone") await this._remove(key);
      else if (outcome === "retry" && failed.length < 5000) failed.push(key);
    }
    next.failed = failed;
    const passDone = job.pending ? next.pending.length === 0 : next.done_listing;
    if (!passDone) {
      await storage.put("send", next);
      await storage.setAlarm(Date.now() + 1000);
      return;
    }
    const round = (job.round || 0) + 1;
    if (failed.length && round < MAX_PUSH_ROUNDS) {
      await storage.put("send", { ann: job.ann, round, pending: failed, failed: [] });
      await storage.setAlarm(Date.now() + 60_000 * round);
      return;
    }
    await storage.delete("send");
  }
}

function announcements(env) {
  const stub = env.ANNOUNCEMENTS.get(env.ANNOUNCEMENTS.idFromName("global"));
  const call = async (path, payload) => {
    const res = await stub.fetch(`https://announcements${path}`, { method: "POST", body: JSON.stringify(payload || {}) });
    return res.json();
  };
  return {
    vapid: () => call("/vapid"),
    subscribe: (subscription, dongle, ip, now) => call("/subscribe", { subscription, dongle, ip, now }),
    unsubscribe: (endpoint) => call("/unsubscribe", { endpoint }),
    recent: (limit) => call("/recent", { limit }),
    latest: () => call("/latest"),
    announce: (title, text, now, by) => call("/announce", { title, text, now, by }),
    stats: () => call("/stats"),
  };
}

// Reads at most `limit` bytes and stops as soon as the body is larger, instead of buffering it whole first.
async function readLimited(request, limit) {
  const len = Number.parseInt(request.headers.get("content-length") || "0", 10);
  if (len > limit) return null;
  if (!request.body) return "";
  const reader = request.body.getReader();
  const parts = [];
  let total = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    total += value.byteLength;
    if (total > limit) {
      await reader.cancel().catch(() => {});
      return null;
    }
    parts.push(value);
  }
  const bytes = new Uint8Array(total);
  let off = 0;
  for (const p of parts) {
    bytes.set(p, off);
    off += p.byteLength;
  }
  return new TextDecoder().decode(bytes);
}

async function readJson(request, limit) {
  if (!(request.headers.get("content-type") || "").toLowerCase().startsWith("application/json")) return null;
  try {
    const text = await readLimited(request, limit);
    if (text === null) return null;
    const body = JSON.parse(text);
    return body && typeof body === "object" && !Array.isArray(body) ? body : null;
  } catch {
    return null;
  }
}

function sameOrigin(request, env) {
  return request.headers.get("origin") === `https://${env.ZONE_NAME}`;
}

const ASSETS = {
  "/sw.js": () => new Response(SERVICE_WORKER, { headers: { "content-type": "application/javascript; charset=utf-8", "cache-control": "no-cache" } }),
  "/manifest.webmanifest": () => new Response(MANIFEST, { headers: { "content-type": "application/manifest+json", "cache-control": "max-age=3600" } }),
  "/icon-192.png": () => png(ICON_192),
  "/icon-512.png": () => png(ICON_512),
  "/apple-touch-icon.png": () => png(ICON_180),
};

function png(b64) {
  return new Response(Uint8Array.from(atob(b64), (c) => c.charCodeAt(0)), { headers: { "content-type": "image/png", "cache-control": "max-age=86400" } });
}

async function handleAnnouncements(request, env, deps, url, now) {
  const ann = () => deps.announcements || announcements(env);  // only touched for these routes
  const path = url.pathname;
  const get = request.method === "GET" || request.method === "HEAD";
  if (get && path === "/notify") return notifyPage();
  if (get && ASSETS[path]) return ASSETS[path]();
  if (get && path === "/api/v1/push/vapid") return json(await ann().vapid());
  if (get && path === "/api/v1/announcements") return relay(await ann().recent(10));
  if (get && path === "/api/v1/announcements/latest") return relay(await ann().latest());
  if (request.method === "POST" && (path === "/api/v1/push/subscribe" || path === "/api/v1/push/unsubscribe")) {
    if (!sameOrigin(request, env)) return json({ error: "bad_origin" }, 403);
    const body = await readJson(request, 4096);
    if (!body) return json({ error: "bad_request" }, 400);
    if (path.endsWith("/unsubscribe")) return relay(await ann().unsubscribe(body.endpoint));
    const ip = (request.headers.get("cf-connecting-ip") || "unknown").slice(0, 64);
    return relay(await ann().subscribe(body.subscription, body.dongle_id, ip, now));
  }
  if (path === "/admin" || path.startsWith("/api/v1/admin/")) {
    const who = await accessIdentity(request, env, deps.fetch || fetch, now);
    if (!who) return htmlPage("권한 없음", "<main><h1>권한 없음</h1><p>운영자 로그인이 필요합니다.</p></main>", "", 403);
    if (get && path === "/admin") return adminPage();
    if (get && path === "/api/v1/admin/stats") return relay(await ann().stats());
    if (request.method === "POST" && path === "/api/v1/admin/announce") {
      if (!sameOrigin(request, env)) return json({ error: "bad_origin" }, 403);
      const body = await readJson(request, 8192);
      if (!body) return json({ error: "bad_request" }, 400);
      return relay(await ann().announce(body.title, body.body, now, who.email));
    }
    return json({ error: "not_found" }, 404);
  }
  return null;
}

function relay(result) {
  return json(result.body, result.status);
}

function registry(env) {
  const stub = env.REGISTRY.get(env.REGISTRY.idFromName("global"));
  const call = async (path, payload) => {
    const res = await stub.fetch(`https://registry${path}`, { method: "POST", body: JSON.stringify(payload) });
    return res.json();
  };
  return {
    lookup: (dongle) => call("/lookup", { dongle }),
    register: (dongle, secretHash, ip, now) => call("/register", { dongle, secretHash, ip, now }),
  };
}

async function register(request, env, deps) {
  const now = deps.now ? deps.now() : Date.now();
  if (!(request.headers.get("content-type") || "").toLowerCase().startsWith("application/json")) {
    return json({ error: "bad_request" }, 400);
  }
  let body;
  try {
    const text = await readLimited(request, MAX_BODY);
    if (text === null) return json({ error: "too_large" }, 413);
    body = JSON.parse(text);
  } catch {
    return json({ error: "bad_json" }, 400);
  }
  if (!body || typeof body !== "object" || Array.isArray(body)) return json({ error: "bad_request" }, 400);
  const keys = Object.keys(body).sort().join(",");
  const dongle = body.dongle_id;
  const secret = body.secret;
  if (keys !== "dongle_id,secret" || !DONGLE_RE.test(dongle) || !SECRET_RE.test(secret)) {
    return json({ error: "bad_request" }, 400);
  }
  const ip = (request.headers.get("cf-connecting-ip") || "unknown").slice(0, 64);
  const result = await (deps.registry || registry(env)).register(dongle, await sha256Hex(secret), ip, now);
  return json(result.body, result.status);
}

export async function handle(request, env, deps = {}) {
  const url = new URL(request.url);
  const announced = await handleAnnouncements(request, env, deps, url, deps.now ? deps.now() : Date.now());
  if (announced) return announced;
  if (url.pathname === "/api/v1/register") {
    if (request.method !== "POST") return json({ error: "method" }, 405, { allow: "POST" });
    return register(request, env, deps);
  }
  if (request.method !== "GET" && request.method !== "HEAD") return json({ error: "method" }, 405);
  if (url.pathname === "/") return page(...LANDING_HTML);
  const m = url.pathname.match(/^\/([0-9a-f]{16})\/?$/);
  if (m) {
    const found = await (deps.registry || registry(env)).lookup(m[1]);
    if (found.ready) {
      return new Response(null, { status: 302, headers: { location: `https://${m[1]}.${env.ZONE_NAME}/`, "cache-control": "no-store" } });
    }
  }
  return page(...NOT_FOUND_HTML, 404);
}

export default {
  fetch(request, env) {
    return handle(request, env);
  },
};
