// Traverse Live connection, ported from the phone app (~/Documents/traverse-viz-app/web/src/net.js, 2026-11-05).
// In the carrot web the page is served by the comma itself, so the socket goes to the same origin:
//   /ws/viz                      services at the app's cadence + CAN batches ("vizCan") on one socket (default)
//   /ws/raw_multiplex + /ws/viz_can   older comma builds without /ws/viz (not over remote access, which has /ws/viz alone)
// Payloads are decoded with the carrot web's own raw capnp decoder (globalThis.CarrotRawCapnp).
export const RAW_SERVICES = ['carState', 'selfdriveState', 'carControl', 'modelV2', 'radarState', 'carrotMan'];
// Asked for only by views that draw the route (options.navi, the pretty mode): carrotNavi carries the whole route
// polyline, so /ws/viz sends it once a second and only on ?navi=1.
export const NAVI_SERVICES = ['carrotNavi', 'navInstructionCarrot'];
// Also only on ?navi=1: the paint on the road and the light's state for the pretty mode (custom.capnp RoadMarks,
// longitudinalPlan). An older comma without them, or without /ws/viz, just never sends them.
export const PRETTY_SERVICES = ['roadMarks', 'longitudinalPlan'];
const HUD = new Set(['carState', 'selfdriveState', 'carrotMan']);
// What moves by itself: the view places these by when the comma sent them (seconds of its own clock, 0 where that is not known).
const TIMED = new Set(['carState', 'modelV2', 'radarState']);
const td = new TextDecoder();
// The comma wants to know how much of what it sent has come (its hello says so): it sends no more than gets here without waiting, so that a
// slow connection shows less often what is, and not in full what was. Said at once after so many bytes, else a little later.
const GOT_BYTES = 8000, GOT_MS = 40;
/** Event.logMonoTime, the first number of a capnp Event, in seconds; 0 where it cannot be read. */
export function eventTime(u8) {
  if (u8.length < 24) return 0;
  const dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength), segments = dv.getUint32(0, true) + 1, root = 4 * (segments + 1 + (segments + 1) % 2);
  if (root + 8 > u8.length) return 0;
  const low = dv.getUint32(root, true);        // a struct pointer to where its numbers are, right after it in the same segment
  if ((low & 3) !== 0) return 0;
  const at = root + 8 + 8 * (low >> 2), nanos = at + 8 <= u8.length ? Number(dv.getBigUint64(at, true)) : 0;
  return nanos > 0 && nanos < 1e17 ? nanos * 1e-9 : 0;
}

export function sameOriginSocketBase(location = globalThis.location) {
  const secure = String(location?.protocol || '') === 'https:';
  return `${secure ? 'wss' : 'ws'}://${location?.host || ''}`;
}

// 'VC' v2 batch: u8 version, u16 count, then fixed 14-byte records (u8 bus, u16 addr, u16 age_ms, u8 len, data[8]).
export function decodeVizCan(u8) {
  if (!u8 || u8.length < 5 || u8[0] !== 0x56 || u8[1] !== 0x43) return null;
  const dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
  const ver = u8[2], count = dv.getUint16(3, true); let o = 5; const frames = [];
  for (let i = 0; i < count && o + 6 <= u8.length; i++) {
    const bus = u8[o], addr = dv.getUint16(o + 1, true), age = dv.getUint16(o + 3, true) / 1000, len = Math.min(u8[o + 5], ver >= 2 ? 8 : 64);
    frames.push({ bus, addr, age, d: u8.slice(o + 6, o + 6 + len) });
    o += ver >= 2 ? 14 : 6 + len;
  }
  return frames;
}

export class TraverseLiveLink {
  constructor(handlers, options = {}) {
    this.h = handlers; this.base = options.base || sameOriginSocketBase(); this.sockets = []; this.running = false;
    this.stat = { viz: 'idle' }; this.bytes = 0; this.legacy = false;
    this.decoder = options.decoder || (() => globalThis.CarrotRawCapnp);
    this.navi = !!options.navi; this.remote = !!options.remote; this.wait = 1000;
    this.WebSocketCtor = options.WebSocket || globalThis.WebSocket;
    this.timers = new Set();
  }
  start() {
    this.stop(); this.running = true; this.legacy = false; this.wait = 1000; this.stat = { viz: 'idle' }; this.open('viz');
  }
  stop() {
    this.running = false;
    for (const t of this.timers) clearTimeout(t);
    this.timers.clear();
    for (const s of this.sockets) { s.onclose = null; s.onmessage = null; try { s.close(); } catch (_) { /* ignore */ } }
    this.sockets = [];
  }
  path(kind) {
    if (kind === 'viz') return this.navi ? '/ws/viz?navi=1' : '/ws/viz';
    if (kind === 'raw') return `/ws/raw_multiplex?services=${(this.navi ? [...RAW_SERVICES, ...NAVI_SERVICES] : RAW_SERVICES).join(',')}`;
    return '/ws/viz_can';
  }
  open(kind) {
    if (!this.running) return;
    const path = this.path(kind);
    let opened = false;
    const ws = new this.WebSocketCtor(`${this.base}${path}`);
    ws.binaryType = 'arraybuffer';
    this.stat[kind] = 'connecting'; this.h.status?.(this.stat);
    ws.onopen = () => { opened = true; this.stat[kind] = 'open'; this.h.status?.(this.stat); };
    let count = 0, bytes = 0, asks = false, timer = 0;
    const got = () => {
      if (timer) { clearTimeout(timer); this.timers.delete(timer); timer = 0; }
      bytes = 0;
      try { ws.send(`got ${count}`); } catch (_) { /* it is closing */ }
    };
    ws.onmessage = (ev) => {
      if (typeof ev.data === 'string') {                  // hello
        try { asks = kind === 'viz' && JSON.parse(ev.data).got === true; } catch (_) { asks = false; }
        if (asks) got();
        return;
      }
      count += 1; bytes += ev.data.byteLength;
      if (asks && bytes >= GOT_BYTES) got();
      else if (asks && !timer) { timer = setTimeout(got, GOT_MS); this.timers.add(timer); }
      const t = performance.now() / 1000; const u8 = new Uint8Array(ev.data); this.bytes += u8.length;
      if (kind === 'can') this.onCan(u8, t); else this.onRaw(u8, t);
    };
    ws.onclose = () => {
      this.stat[kind] = 'closed'; this.h.status?.(this.stat);
      this.sockets = this.sockets.filter((s) => s !== ws);
      if (!this.running) return;
      if (kind === 'viz' && !opened && !this.legacy && !this.remote) {        // endpoint missing on this comma build
        this.legacy = true; delete this.stat.viz; this.open('raw'); this.open('can'); return;
      }
      // over the tunnel every try costs, and where the login has ended none will do
      this.wait = this.remote && !opened ? Math.min(this.wait * 2, 15000) : 1000;
      const timer = setTimeout(() => { this.timers.delete(timer); this.open(kind); }, this.wait);
      this.timers.add(timer);
    };
    ws.onerror = () => { try { ws.close(); } catch (_) { /* ignore */ } };
    this.sockets.push(ws);
  }
  isOpen() {
    return this.legacy ? (this.stat.raw === 'open' && this.stat.can === 'open') : this.stat.viz === 'open';
  }
  onRaw(u8, t) {
    const n = u8[0]; let svc = td.decode(u8.subarray(1, 1 + n)); const payload = u8.subarray(1 + n);
    const same = svc === 'carrotNavi=';      // the comma left the points of the route away: they are those of the one before
    if (same) svc = 'carrotNavi';
    if (svc === 'vizCan') { this.onCan(payload, t); return; }
    const C = this.decoder();
    if (!C) return;
    let d = null, made = 0;
    try {
      if (NAVI_SERVICES.includes(svc)) {
        const event = C.decodeReplayEvent?.(payload, svc);
        if (!event) return;
        // An explicitly invalid instruction must clear the last maneuver immediately.
        d = event.valid === false ? null : event.decoded;
        if (svc === 'carrotNavi' && d?.route) { if (!same) this.way = d.route.polyline; else if (this.way) d.route.polyline = this.way; }
      } else if (PRETTY_SERVICES.includes(svc)) {      // one the comma itself calls invalid says nothing (roadMarks has a valid of its own besides)
        const event = C.decodeReplayEvent?.(payload, svc);
        d = event?.decoded && event.valid !== false ? event.decoded : null;
        if (d && svc === 'roadMarks') d = { ...d, madeAt: Number(event.logMonoTime) };      // when the comma made it, by the clock of timestampEof
        made = eventTime(payload);
      }
      else {
        d = HUD.has(svc) ? C.decodeHudEvent(svc, payload) : C.decodeOverlayEvent(svc, payload);
        if (TIMED.has(svc)) made = eventTime(payload);
      }
    } catch (e) { return; }
    this.h.raw?.(svc, d, t, made);
  }
  onCan(u8, t) {
    const frames = decodeVizCan(u8);
    if (frames) this.h.can?.(frames, t);
  }
}
