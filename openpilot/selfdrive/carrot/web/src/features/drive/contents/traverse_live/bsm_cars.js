// Cars beside and behind us, from the blind spot message, for the 3D view (user request 2026-12-02).
//
// 0x142 BCMBlindSpotMonitor (bus 0, 10 Hz): byte0 bit6 / bit7 = left / right zone lit; byte4 / byte5 = that side's
// approach speed in km/h, signed (the other car's speed minus ours; the low-speed bus's LfLnChngThrtAprchSpd /
// RtLnChngThrtAprchSpd, passed on by the body module). 0x80 = a car is there but has no speed (mostly right beside
// us); 0 while lit = it has gone, the lamp stays on ~0.5 s more. Nothing on the comma's buses gives its distance
// (docs/traverse_bsm_can_20261202.md), so the position is estimated from Traverse logs (4 drives, 146 zone events):
// - A car coming from behind (speed > 0): of 25 that went on to the front radar, the zone lit 5.2 s (median; p10-p90
//   3.3-6.7 s) before the radar picked the car up, at 6.2 m from the radar = 7.8 m ahead of the camera. The car starts
//   that far back and moves at the reported speed: it reaches the radar's spot 0.8 s early or late at the median
//   (p90 1.9 s), e.g. 4.5 m at +20 km/h. The zone mostly goes off 0.5-2 s before that pickup, when the car's rear is
//   0-5 m ahead of the camera (~3 m at the median), so the estimate stops at X_FRONT.
// - Another number after a while with no speed, the estimate already up front: the next car coming (heavy traffic).
// - 0x80 for longer than SETTLE_S since the last speed: a car keeping pace beside us; the estimate eases there.
// - A car we pass: the front radar last sees it about 7 m ahead, falling back, and the zone lights ~3 s later; it goes
//   on from where this view last drew it, at its speed then. Speeds below -8 m/s are not cars we pass.
// - Only 0x80 and nothing seen before: beside our rear half, not moving relative to us.
// It is never drawn further forward than X_FRONT while only the zone sees it (the front sensors see it from there),
// fades while a camera/radar car is drawn where it would be, and goes when the zone goes off or reports 0.
import { signed } from './state.js';
import { coastV } from './tracker.js';

export const BSM_BUS = 0;
export const BSM_ADDR = 0x142;
export const NO_SPEED = 0x80;
const PICKUP_X = 7.8;          // the front radar's first report of a passing car (its rear, from the camera)
const LIT_TO_PICKUP_S = 5.2;
const X_FRONT = 2.0;           // the estimated car's rear, at most here: it then spans 2-6.8 m (our front bumper +1.6 m)
const X_BESIDE = -4.0;         // nothing known: spans -4.0..+0.8 m, beside us (our rear bumper is at -3.6 m)
const X_BACK = -50.0;
const HANDOFF_GAP = 9.0;       // a drawn car less than this ahead of the estimate is the same car
export const WINDOW_COVER = 6.0;   // who is seen through our windows is right beside us: a drawn car farther ahead is another
const MEMORY_S = 8.0;          // a car seen falling back in that lane this recently is the one that lit the zone
const PASSED_V = -8.0;         // m/s; faster than this backwards: not a car we pass (a stopped car, a sign)
const LANE_HALF_WIDTH = 1.8;
const DEFAULT_LANE_Y = 3.6;
const FADE_IN_S = 0.4, FADE_OUT_S = 0.5;
const SPEED_FRESH_S = 0.6;
const NEXT_CAR_S = 1.0;        // no speed this long, then a speed again with the estimate up front: a new car
const SETTLE_S = 3.0;          // 0x80 this long after the last speed (an approaching car reaches the radar ~2.8 s after)
const SETTLE_TAU_S = 2.0;

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

/** The zone reading for one side (0 left, 1 right) of a 0x142 frame: off, gone (lit, 0), beside (lit, 0x80), speed. */
export function bsmReading(d, side) {
  if (!d || d.length < 6) return { kind: 'off', kph: null };
  if (!((d[0] >> (6 + side)) & 1)) return { kind: 'off', kph: null };
  const b = d[4 + side];
  if (b === NO_SPEED) return { kind: 'beside', kph: null };
  if (b === 0) return { kind: 'gone', kph: null };
  return { kind: 'speed', kph: signed(b, 8) };
}

/** Centre of the lane next to ours at the car, y left-positive: from the drawn lane lines, else a 3.6 m lane. */
export function sideLaneY(lines, side) {
  const at = (pts) => {
    if (!pts || pts.length < 2) return null;
    let best = null;
    for (const p of pts) if (best === null || Math.abs(p[0]) < Math.abs(best[0])) best = p;
    return best && Number.isFinite(best[1]) ? best[1] : null;
  };
  const [outer, inner] = side === 0 ? [lines?.[0], lines?.[1]] : [lines?.[3], lines?.[2]];
  const a = at(outer?.pts), b = at(inner?.pts);
  const sign = side === 0 ? 1 : -1;
  if (a !== null && b !== null && (outer.prob ?? 0) > 0.3 && (inner.prob ?? 0) > 0.3) {
    const width = Math.abs(a - b);
    if (width > 2.4 && width < 4.8 && (a + b) * sign > 0) return (a + b) / 2;
  }
  if (b !== null && (inner.prob ?? 0) > 0.3 && b * sign > 0.8 && b * sign < 3.0) return b + sign * 1.8;
  return sign * DEFAULT_LANE_Y;
}

export class BsmCars {
  constructor() { this.g = [null, null]; this.mem = [null, null]; this.leaving = []; this.t = null; this.n = 0; }

  /**
   * t: seconds; frame: the latest 0x142 bytes (or null when stale); laneY: [left, right] lane centres;
   * objs: the cars this view draws (tracker output: x, y, alpha, h); windows: [left, right], somebody is seen there through our
   * windows (state.js seenBeside), which counts as a lamp that knows no speed. Returns the estimated cars to draw.
   */
  update(t, frame, laneY, objs, windows = null) {
    const dt = this.t === null ? 0.1 : clamp(t - this.t, 0, 0.5); this.t = t;
    const out = [];
    for (const side of [0, 1]) {
      const y = laneY?.[side] ?? (side === 0 ? DEFAULT_LANE_Y : -DEFAULT_LANE_Y);
      let r = bsmReading(frame, side);
      const lamp = r.kind !== 'off';
      const seen = !!windows?.[side];
      if (seen && (r.kind === 'off' || r.kind === 'gone')) r = { kind: 'beside', kph: null };
      const near = nearestInLane(objs, y);
      if (near && near.v < -0.3 && near.v > PASSED_V && near.x < 15) this.mem[side] = { t, x: near.x, v: near.v };
      const past = this.mem[side], mem = seen && past && past.x + past.v * (t - past.t) > WINDOW_COVER ? null : past;
      let g = this.g[side];
      if (r.kind === 'off' || r.kind === 'gone') {
        if (g) g.ended = true;
      } else if (!g || g.ended) {
        g = this.g[side] = this.start(t, r, mem);
      } else if (r.kind === 'speed' && r.kph > 0 && t - g.kphT >= NEXT_CAR_S && t - g.born >= NEXT_CAR_S && g.x >= X_FRONT - 1) {
        g.ended = true; g.side = side; this.leaving.push(g);   // the one up front fades; the next one starts behind
        g = this.g[side] = this.start(t, r, null);
      }
      if (!g) continue;
      if (!g.ended) g.lamp = lamp;
      g.window = seen && !g.ended;
      if (!g.ended && r.kind === 'speed') {
        const v = r.kph / 3.6;
        g.v = g.fresh ? v : g.v + (v - g.v) * Math.min(1, dt / 0.3);
        g.kph = r.kph; g.kphT = t;
      }
      g.fresh = false;
      if (!g.ended && r.kind === 'beside' && t - Math.max(g.kphT, g.born) > SETTLE_S) {
        g.v -= g.v * Math.min(1, dt / 0.5); g.x += (X_BESIDE - g.x) * Math.min(1, dt / SETTLE_TAU_S);
      }
      g.x = clamp(g.x + g.v * dt, X_BACK, X_FRONT);
      if (seen && !(near && near.x < WINDOW_COVER)) g.passed = false;   // that was another one
      let hide = g.ended || g.passed || g.x <= X_BACK;
      if (!g.ended && near && near.x < (seen ? Math.min(g.x + HANDOFF_GAP, WINDOW_COVER) : g.x + HANDOFF_GAP)) {
        hide = true;
        if (near.v > 0.3) g.passed = true;                     // it went ahead: the front sensors have it now
        else { g.x = Math.min(near.x, X_FRONT); if (near.v < -0.3) g.v = near.v; }
      }
      g.alpha = hide ? Math.max(0, g.alpha - dt / FADE_OUT_S) : Math.min(1, g.alpha + dt / FADE_IN_S);
      g.y = y;
      if (g.ended && g.alpha <= 0) { this.g[side] = null; continue; }
      out.push(...this.draw(g, side, t));
    }
    for (const old of this.leaving) { old.alpha = Math.max(0, old.alpha - dt / FADE_OUT_S); old.x = clamp(old.x + old.v * dt, X_BACK, X_FRONT); }
    this.leaving = this.leaving.filter((old) => old.alpha > 0);
    for (const old of this.leaving) out.push(...this.draw(old, old.side, t));
    return out;
  }

  draw(g, side, t) {
    if (g.alpha <= 0) return [];
    const a = g.alpha;
    return [{ key: `bsm${side}-${g.uid}`, uid: 1000 + g.uid, side, x: g.x, y: g.y, alpha: a * a * (3 - 2 * a), lamp: g.lamp !== false, window: !!g.window,
      kph: !g.ended && t - g.kphT <= SPEED_FRESH_S ? g.kph : null }];
  }

  start(t, r, mem) {
    this.n += 1;
    const g = { uid: this.n, born: t, x: X_BESIDE, v: 0, alpha: 0, ended: false, passed: false, fresh: true, kph: null, kphT: -1e9, y: 0 };
    if (r.kind === 'speed' && r.kph > 0) {
      g.x = clamp(PICKUP_X - (r.kph / 3.6) * LIT_TO_PICKUP_S, X_BACK, X_FRONT);
    } else if (mem && t - mem.t <= MEMORY_S) {
      g.x = clamp(mem.x + mem.v * (t - mem.t), X_BESIDE - 8, X_FRONT); g.v = mem.v; g.fresh = r.kind !== 'speed';
    }
    return g;
  }
}

// The drawn car nearest behind in that lane (smallest x), with its speed relative to us.
function nearestInLane(objs, laneY) {
  let best = null;
  for (const o of objs || []) {
    if ((o.alpha ?? 1) < 0.2 || o.m === 'ped' || !(o.x > -8 && o.x < 40) || Math.abs(o.y - laneY) > LANE_HALF_WIDTH) continue;
    if (!best || o.x < best.x) best = o;
  }
  return best ? { x: best.x, v: Array.isArray(best.h) ? coastV(best.h) : 0 } : null;
}

/** Detections ({key, x, y}) with the short position history BsmCars reads their speed from, for views without the
 * 3D view's tracker (the pretty mode). hist: a Map kept by the caller. */
export function withHistory(hist, t, dets) {
  const out = [];
  for (const d of dets || []) {
    const h = (hist.get(d.key) || []).filter((p) => t - p[0] <= 0.6 && t >= p[0]);
    h.push([t, d.x, d.y]); hist.set(d.key, h);
    out.push({ ...d, alpha: 1, h });
  }
  for (const [key, h] of hist) if (!h.length || t - h[h.length - 1][0] > 1.0) hist.delete(key);
  return out;
}
