// FFSD mode: everything on the road moves as one. There is one place of our car (EgoClock), worked out again and again from what the comma
// says and carried on in between; the road (ffsd_lines.js), what is painted on it, side roads, posts, the light and the cars
// (ffsd_tracks.js) all lie on the ground and are drawn from there. A message that puts something elsewhere moves nothing at once: it glides,
// at the speed it had. What this gives is a view like pretty mode's (PrettySmoother and RoadPaint), with the roads there are in `roads`.
import { FRONT_M, PATH_FAR_M, PATH_MIN_END_M, PrettySmoother, ROAD_NEAR_M, SCENE_FAR_M, approach, lateralAt, smooth, steadyPath, turnsOff } from './pretty_model.js';
import { HATCH, MARKS_FRESH_S, PICTURE_MAX_S, RoadPaint, marksFresh } from './pretty_marks.js';
import { JOIN_LONG_M, JOIN_M, SideRoads } from './pretty_sides.js';
import { CommaTime, EgoClock, Follow, Shape, onGround, settle } from './ffsd_clock.js';
import { ModelRoad, PASSED_M, SteadyLines, toldRoad } from './ffsd_lines.js';
import { Tracks } from './ffsd_tracks.js';
import { NOSE_M } from './ffsd_look.js';
import { RADAR_STALE_S, othersSeenAt, soundOthers } from './state.js';
import { LaneChange } from './lane_change.js';
import { hatchingAt, holdHatching } from './hatching.js';

const CS_LATE_S = 0.015, MODEL_LATE_S = 0.09;       // how old they are when they come, where the comma's times are not known
const MODEL_AFTER_S = 0.45, SURE_S = 1.5;
const LATE_S = 1.2;                             // nothing at all for so long is a slow connection yet: the road goes on under us as it was last told
const FADE_S = 0.4, GAIN = 0.25, MOVE_ON = 0.35, MOVE_SIDE = 0.25, TIE_ON = 0.25, TIE_SIDE = 0.4, LATE_M = 2.5, LATE_FOR = 5, GLIDE = 5, AWAY_M = 1.6;
const PATH_AT = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 14, 16, 18, 20, 23, 26, 30, 36, 43, 51, 60, 70, 81, 95], PATH_GLIDE = 4, PATH_FADE_S = 0.35, ANCHOR_M = 14, WAY_ON_M = 6, WAY_LEAST_M = 8, WAY_FAR_M = 130, WAY_STEEP = 1.7;
const STOP_S = 0.3, STOP_GLIDE = 15, TURNED_OFF = [0.5, 0.8];       // the cosine of how far our way has turned from the road that ends: 60 to 37 degrees
const ARROW_AHEAD_M = 3, ARROW_BESIDE_M = 1;
const BACKWARD_MPS = -0.3, CREEP_MPS = 0.2;
const finite = (v, fallback = 0) => (Number.isFinite(Number(v)) ? Number(v) : fallback), clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const easy = (v) => v * v * (3 - 2 * v);

/** Something with corners on the ground that comes, moves a little and goes. */
class Laid {
  constructor(key, pts, more) { this.key = key; this.shape = new Shape(pts); this.out = new Float64Array(pts.length); this.vis = 0; this.on = true; this.alpha = new Follow(more.target); Object.assign(this, more); }
  /** Seen from our car; returns how much of it there is. */
  step(ego, dt, on = MOVE_ON, side = MOVE_SIDE) {
    this.vis = approach(this.vis, this.on ? 1 : 0, dt, FADE_S);
    this.shape.seen(ego, this.out, dt, GLIDE, on, side);
    return easy(this.vis) * clamp(this.alpha.to(this.target, 6, dt), 0, 1);
  }
}
/** Keeps what lies on the ground by its name; one that is suddenly somewhere else goes where it was and comes anew. */
class Ground {
  constructor() { this.all = new Map(); this.uid = 0; }
  clear() { this.all.clear(); }
  lose() { for (const o of this.all.values()) o.on = false; }
  hear(name, pts, more, away = AWAY_M) {
    const old = this.all.get(name);
    if (old && old.shape.pts.length === pts.length) {
      const worst = far(old.shape, pts);
      if (worst < away || (old.astray = (old.astray || 0) + 1) < 3) {
        if (worst < away) { old.astray = 0; old.shape.hear(pts, GAIN); }
        old.on = true; Object.assign(old, more);
        return old;
      }
    }
    if (old) this.part(name);
    const o = new Laid(`${name}#${++this.uid}`, pts, more);
    this.all.set(name, o);
    return o;
  }
  /** What has this name goes; the next one of it is another. */
  part(name) { const old = this.all.get(name); old.on = false; this.all.delete(name); this.all.set(`${name}~${++this.uid}`, old); }
  sweep() { for (const [key, o] of this.all) if (!o.on && o.vis <= 0) this.all.delete(key); }
}
/** How far the worst corner would move. */
function far(shape, pts) {
  let worst = 0;
  for (let i = 0; i < pts.length; i += 2) worst = Math.max(worst, Math.hypot(pts[i] - shape.pts[i], pts[i + 1] - shape.pts[i + 1]));
  return worst;
}
/** An outline that always turns the same way round and always begins at the same corner. */
function turned(xy) {
  const n = xy.length >> 1;
  let area = 0;
  for (let i = 0, j = n - 1; i < n; j = i++) area += xy[2 * j] * xy[2 * i + 1] - xy[2 * i] * xy[2 * j + 1];
  if (area >= 0) return xy;
  const out = new Float64Array(2 * n);
  for (let i = 0; i < n; i++) { out[2 * i] = xy[2 * (n - 1 - i)]; out[2 * i + 1] = xy[2 * (n - 1 - i) + 1]; }
  return out;
}
const outline = (xy) => Array.isArray(xy) && xy.length >= 6 && xy.length <= 800 && xy.length % 2 === 0 && xy.every((v, i) => Number.isFinite(v) && (i % 2 ? Math.abs(v) < 60 : v > -20 && v < 150));
const sound = (alpha) => alpha === undefined || Number.isFinite(alpha), part = (alpha) => clamp(finite(alpha, 1), 0, 1);

class SteadySides extends SideRoads {
  constructor() { super(); this.ground = new Ground(); }
  clear() { super.clear(); this.ground?.clear(); }
  lose() { this.barOn = false; this.ground.lose(); }
  observe(sides, pose, ends = false) {
    this.lose(); this.barOn = ends;
    for (const side of (Array.isArray(sides) ? sides : []).slice(0, 8)) {
      const n = Array.isArray(side?.near) ? side.near.length >> 1 : 0, good = (list, k) => Array.isArray(list) && list.length === k && list.every((v) => Number.isFinite(v) && Math.abs(v) < 300);
      if (n < 3 || n > 24 || !good(side.near, 2 * n) || !good(side.far, 2 * n) || !sound(side.alpha)) continue;
      const inner = good(side.inner, 4) ? side.inner : [side.near[0], side.near[1], side.far[0], side.far[1]];
      const name = `${side.id}|${n}`, pts = onGround([...side.near, ...side.far, ...inner], pose), old = this.ground.all.get(name);
      // its corners are led over slowly; too far off for that it goes, and comes anew where it belongs
      if (old) { const { off } = old.shape; old.late = Math.max(Math.hypot(off[0], off[1]), Math.hypot(off[2 * n], off[2 * n + 1])) > LATE_M ? (old.late || 0) + 1 : 0; if (old.late > LATE_FOR) this.ground.part(name); }
      const o = this.ground.hear(name, pts, { told: pts, n, target: part(side.alpha), centerLine: side.centerLine === true, inner: good(side.inner, 4) }, 2.5);
      o.line ??= side.centerLine === true ? 1 : 0;
    }
  }
  /** Where the messages have the two corners of each, seen from our car, and how far ahead of that they are drawn: [[x, y, x, y, over, over], ...]. */
  corners(ego) {
    const out = [], { x, y, cos: c, sin: s } = ego;
    for (const { on, n, told, shape: { pts, off } } of this.ground.all.values()) {
      if (!on || !told) continue;
      const one = [];
      for (const i of [0, 2 * n]) one.push((told[i] - x) * c - (told[i + 1] - y) * s, (told[i] - x) * s + (told[i + 1] - y) * c);
      for (const i of [0, 2 * n]) one.push((pts[i] + off[i] - told[i]) * c - (pts[i + 1] + off[i + 1] - told[i + 1]) * s);
      out.push(one);
    }
    return out;
  }
  update(ego, dt) {
    const out = [];
    for (const o of this.ground.all.values()) {
      const alpha = o.step(ego, dt, TIE_ON, TIE_SIDE), { n, out: here } = o;
      o.line = approach(o.line, o.centerLine ? 1 : 0, dt, FADE_S);
      let x0 = Infinity, x1 = -Infinity;
      for (let i = 0; i < 4 * n; i += 2) { x0 = Math.min(x0, here[i]); x1 = Math.max(x1, here[i]); }
      if (alpha < 0.004 || x1 < -70 || x0 > SCENE_FAR_M) continue;
      if (!o.near) { const [near, far_, middle] = this.curves(); o.near = near; o.far = far_; o.middle = middle; }
      o.here = here; this.shape(o);
      out.push({ key: o.key, alpha, near: o.near, far: o.far, middle: o.middle, line: o.line, inner: o.inner ? here.subarray(4 * n, 4 * n + 4) : null, from: Math.min(here[0], here[2 * n]), at: (here[0] + here[2 * n]) / 2, to: Math.max(here[0], here[2 * n]) });
    }
    this.ground.sweep();
    return out;
  }
  /** Theirs led to the very ends of ours, as SideRoads.join does. They glide along it slowly, and across it as fast as
   * our kerb is drawn over, so that there is no step between the two. */
  join(list, lines, ego, dt) {
    for (const o of list) for (const curve of [o.near, o.far]) {
      const end = lines?.kerbEnd(curve.x[0], curve.y[0], curve === o.near) ?? null, tie = curve.tie ||= { on: new Follow(), side: new Follow(), turn: new Follow(), met: new Follow() };
      const { x, y, s, c, m } = curve, dx = end ? end.x - x[0] : 0, dy = end ? end.y - y[0] : 0, w = end ? lines.show * (1 - smooth(Math.hypot(dx, dy), JOIN_M, 2 * JOIN_M)) * smooth(o.alpha, 0.93, 1) : 0;       // (ours is open up to there only when all of theirs is there)
      // along our kerb and across it: along it the gap in ours comes to them as well (ffsd_lines.js)
      if (end) { tie.sin = end.sin; tie.cos = end.cos; }
      const { sin: es = 0, cos: ec = 1 } = tie, on = tie.on.to(w * (dx * ec + dy * es), 5, dt, TIE_ON), aside = tie.side.to(w * (dy * ec - dx * es), 8, dt, TIE_SIDE);
      curve.met = clamp(tie.met.to(end ? end.w * lines.show : 0, 6, dt), 0, 1);
      const turn = tie.turn.to(end ? w * Math.atan2(c[0] * end.sin - s[0] * end.cos, c[0] * end.cos + s[0] * end.sin) : 0, 5, dt, 0.6), over = on * ec - aside * es, side = on * es + aside * ec;
      if (Math.abs(over) + Math.abs(side) > 1e-4) {
        for (let k = 0, d = 0, px = x[0], py = y[0]; k < m; k++) {
          d += Math.hypot(x[k] - px, y[k] - py); px = x[k]; py = y[k];
          const f = 1 - smooth(d, 0, JOIN_LONG_M);
          if (f <= 0) break;
          x[k] += over * f; y[k] += side * f;
        }
        curve.finish(curve.out);
      }
      const cos = Math.cos(turn), sin = Math.sin(turn), c0 = c[0], s0 = s[0];
      c[0] = c0 * cos - s0 * sin; s[0] = s0 * cos + c0 * sin;
    }
  }
  curves() { const Curve = this.bar.constructor; return [new Curve(), new Curve(), new Curve()]; }
}

/** Our own way: the model's path, laid on the ground when it was told, always beginning at our bumper. */
class Way {
  constructor() { this.now = null; this.left = new Float64Array(PATH_AT.length); this.going = new Float64Array(PATH_AT.length); this.y = new Float64Array(PATH_AT.length); this.show = 0; this.end = new Follow(); this.turns = Infinity; }
  /** The model's path always further ahead, as far as it does not turn off to the side (turns: how far ahead that is), and straight on to
   * where nothing is drawn any more. */
  whole(points) {
    const at = [];
    this.turns = Infinity;
    for (const [x, y] of points) {
      const last = at[at.length - 1];
      if (last && Math.abs(y - last[1]) > WAY_STEEP * (x - last[0]) && Math.hypot(x - last[0], y - last[1]) > 0.5) { this.turns = last[0]; break; }
      if (!last || x > last[0] + 0.5) at.push([x, y]);
    }
    if (at.length < 2) at.push([at[0][0] + 1, at[0][1]]);
    const [x, y] = at[at.length - 1], a = at[Math.max(0, at.findLastIndex((q) => q[0] < x - WAY_ON_M))], slope = x > a[0] ? clamp((y - a[1]) / (x - a[0]), -WAY_STEEP, WAY_STEEP) : 0;
    at.push([x + WAY_FAR_M, y + slope * WAY_FAR_M]);
    return at.flat();
  }
  /** Lateral places of `pts` (x, y ahead of each other on the ground) at PATH_AT, seen from p, on a smooth curve through them. */
  seen(pts, p, out = new Float64Array(PATH_AT.length)) {
    const c = Math.cos(p.h), s = Math.sin(p.h), xs = [], ys = [];
    for (let i = 0; i < pts.length; i += 2) {
      const dx = pts[i] - p.x, dy = pts[i + 1] - p.y, x = dx * c - dy * s;
      if (!xs.length || x > xs[xs.length - 1] + 0.05) { xs.push(x); ys.push(dx * s + dy * c); }
    }
    const n = xs.length, run = (i) => (ys[i + 1] - ys[i]) / (xs[i + 1] - xs[i]);
    if (n < 2) return out.fill(ys[0]);
    const slope = (i) => { if (i === 0 || i === n - 1) return run(i ? n - 2 : 0); const a = xs[i] - xs[i - 1], b = xs[i + 1] - xs[i]; return (run(i - 1) * b + run(i) * a) / (a + b); };
    let i = 0, m0 = slope(0), m1 = slope(1);
    for (let k = 0; k < PATH_AT.length; k++) {
      while (i < n - 2 && xs[i + 1] < PATH_AT[k]) { i++; m0 = m1; m1 = slope(i + 1); }
      const h = xs[i + 1] - xs[i], u = (PATH_AT[k] - xs[i]) / h, v = 1 - u;
      out[k] = u < 0 ? ys[0] + m0 * Math.max(-1, u) * h : u > 1 ? ys[n - 1] : ys[i] * v * v * (1 + 2 * u) + ys[i + 1] * u * u * (3 - 2 * u) + h * u * v * (m0 * v - m1 * u);
    }
    return out;
  }
  hear(points, pose, clock) {
    const pts = onGround(this.whole(points), pose), was = this.now;
    this.now = pts;
    if (!was || this.show <= 0) { this.left.fill(0); this.going.fill(0); return; }
    // what is drawn stays, and goes on as fast as it did
    const h = 0.02, here = clock, before = { x: here.x - here.v * h * here.cos, y: here.y + here.v * h * here.sin, h: here.h - here.w * h };
    const a = this.seen(was, here), b = this.seen(pts, here), a0 = this.seen(was, before), b0 = this.seen(pts, before);
    for (let k = 0; k < a.length; k++) { this.left[k] += a[k] - b[k]; this.going[k] += clamp((a[k] - a0[k] - b[k] + b0[k]) / h, -5, 5); }
  }
  /** Returns { path: [[x, y], ...], opacity, end }. lead: how far ahead what we follow is, and how much faster than us it goes. */
  step(clock, dt, on, end, lead) {
    this.show = approach(this.show, on && this.now ? 1 : 0, dt, PATH_FADE_S);
    if (!this.now || (this.show <= 0 && !on)) return { path: [], opacity: 0, end: this.end.value ?? PATH_FAR_M };
    this.seen(this.now, clock, this.y);
    for (let k = 0; k < PATH_AT.length; k++) { settle(this.left, this.going, k, PATH_GLIDE, dt); this.y[k] += this.left[k]; }
    const nose = this.y[1] + (this.y[2] - this.y[1]) * (NOSE_M - PATH_AT[1]), path = PATH_AT.map((x, k) => [x, this.y[k] - nose * (1 - smooth(x, NOSE_M, NOSE_M + ANCHOR_M))]);
    const own = clamp(Math.min(Number.isFinite(end) ? end : PATH_FAR_M, this.turns), PATH_MIN_END_M, PATH_FAR_M), behind = lead ? Math.max(NOSE_M + 1.2, lead.forward + 1) : Infinity;
    this.end.to(Math.min(own, behind), 3.2, dt, 30, behind < own ? lead.speed : 0);
    return { path, opacity: easy(this.show), end: this.end.value };
  }
}

/** Where our own way ends because the road does: at the line across its end (SteadyLines.barAt), if it goes on over that line. A way that has
 * turned off to the side by then goes on, and so does ours once we are over the line. Neither how far it is nor how much is ever changed in
 * one go, also when the road itself is lost while we turn. */
class WayStop {
  constructor() { this.at = new Follow(); this.w = 0; this.fresh = true; }
  /** turns: how far ahead the way turns off, Infinity where it does not. Returns { x: metres ahead, w: how much of the way is gone there }
   * or null. */
  step(bar, path, turns, dt, speed) {
    let to = null, w = 0; const { fresh } = this;
    this.fresh = !path.length;
    if (this.fresh) { this.w = 0; return null; }
    if (bar) {
      const over = ([x, y]) => (x - bar.x) * bar.fx + (y - bar.y) * bar.fy, here = over([0, 0]);
      for (let k = 1, was = over(path[0]); k < path.length && to === null; k++) {
        const now = over(path[k]);
        if (now >= 0) {
          const [x0, y0] = path[k - 1], [x1, y1] = path[k], long = Math.hypot(x1 - x0, y1 - y0);
          to = was < 0 ? x0 + (x1 - x0) * was / (was - now) : -here;
          w = to > turns ? 0 : bar.w * smooth(-here, ...PASSED_M) * smooth(((x1 - x0) * bar.fx + (y1 - y0) * bar.fy) / long, ...TURNED_OFF);
        }
        was = now;
      }
    }
    if (to !== null && this.w <= 0) this.at.jump(to); else if (this.at.value !== null) this.at.to(to ?? this.at.value - speed * dt, STOP_GLIDE, dt, Infinity, -speed);
    this.w = fresh ? w : approach(this.w, w, dt, STOP_S);
    return this.w > 0 ? { x: this.at.value, w: this.w } : null;
  }
}

/** RoadPaint's light and lane strip, with everything else on the one ground. */
class SteadyPaint extends RoadPaint {
  constructor(clock) {
    super();
    this.clock = clock; this.ego = clock; this.lines = new SteadyLines(); this.leaving = []; this.model = new ModelRoad(); this.change = new LaneChange(); this.sides = new SteadySides(); this.onRoad = new Ground(); this.standing = new Ground();
    this.toldAt = this.sureAt = -99; this.near = this.lines.near; this.heardModel = 0; this.lightAt = new Follow(); this.lightSide = new Follow();
  }
  reset() {
    this.msg = null; this.t = null; this.takenAt = 0; this.toldAt = -99; this.leaving = [];
    this.lines.reset(); this.sides.clear(); this.onRoad?.clear(); this.standing?.clear();
  }
  reach(near) { this.near = near; this.lines.reach(near); for (const one of this.leaving) one.reach(near); }

  /** A message's road: into the one we have, or a new one that takes its place when it is another road. */
  road(road, pose) {
    if (!this.lines.hear(road, pose)) this.instead(road, pose);
  }
  instead(road, pose) {
    this.lines.lose(); this.leaving.push(this.lines);
    const next = new SteadyLines(); next.reach(this.near); next.shape = this.lines.shape;
    this.lines = next; next.hear(road, pose);
  }
  /** input: prettyInput's road; marks: the roadMarks that count now, or null, their picture taken at `takenAt` by our clock; st: the live state. */
  step(input, marks, takenAt, st, types, view, t, dt) {
    const { clock } = this;
    this.t = t; this.takenAt = takenAt;
    if (!marks) { if (this.msg) { this.onRoad.lose(); this.standing.lose(); this.sides.lose(); } this.msg = null; } else if (marks !== this.msg) { this.msg = marks; this.observe(marks); }
    // while nobody tells the road, it goes on as the model sees it: the same road, by its own lines
    const { md, told } = st, live = md && t - st.rx.model < MARKS_FRESH_S;
    if (live && told.md.n !== this.heardModel) {
      this.heardModel = told.md.n;
      const quiet = t - this.toldAt > MODEL_AFTER_S, road = quiet ? this.model.read(md, types, this.lines.width || 3.4) : null, pose = clock.at(view.modelAt);
      pose.t = view.modelAt;
      if (quiet && this.lines.keep(this.change, md, pose, { signal: +!!st.cs.rb - +!!st.cs.lb, speed: clock.v }, road)) { if (!this.change.unseen) this.sureAt = t; }
      else if (road?.sure) { this.road(road, pose); this.sureAt = t; }
      else if (quiet && !(this.lines.total && this.lines.sure && t - Math.max(this.toldAt, this.sureAt) < SURE_S)) {      // only where we mean to go: a lane's width along it
        if (!road) this.lines.lose(); else if (this.lines.total && this.lines.sure) this.instead(road, pose); else this.road(road, pose);
      }
    } else if (!live && t - this.toldAt > MODEL_AFTER_S && !(t - st.rx.model < LATE_S)) this.lines.lose();
    this.lines.corners = this.sides.corners(clock);
    const lines = this.lines.update(clock, dt) ? this.lines : null, roads = [];
    this.leaving = this.leaving.filter((one) => { const there = one.update(clock, dt); if (!there) one.reset(); return there; });
    for (const one of this.leaving) roads.push({ lines: one, w: easy(one.show) * one.square });
    if (lines) roads.push({ lines, w: easy(lines.show) * lines.square });
    const middle = lines ? (x) => lines.at(lines.lat, x) : (x) => lateralAt(view.path, Math.max(0, x)) ?? 0;
    const paint = this.moveMarks(dt, middle), posts = this.movePosts(dt), sides = this.sides.update(clock, dt);
    this.sides.join(sides, lines, clock, dt);
    const wall = this.sides.wall(sides, dt), signal = this.shine(input, paint, view, t, dt, middle);
    const strip = this.strip.update(marks ? marks.laneCount : 0, marks ? marks.laneIndex : 0, dt);
    const quiet = 1 - sides.reduce((most, o) => Math.max(most, o.alpha * smooth(o.at, -30, -18) * (1 - smooth(o.at, 40, 55))), 0);
    return { road: paint.length || posts.length || lines || signal || strip || sides.length ? { marks: paint, posts, lines, signal, strip, sides: sides.length ? sides : null, wall, quiet } : null, roads };
  }
  observe(msg) {
    const pose = this.clock.at(this.takenAt), used = new Set(), road = toldRoad(msg), hatching = [];
    this.onRoad.lose(); this.standing.lose();
    for (const m of (msg.marks || []).slice(0, 200)) {
      if (!m || !sound(m.alpha) || !outline(m.xy)) continue;
      let name = `${m.id}|${m.kind}`;
      while (used.has(name)) name += '+';
      used.add(name);
      const pts = turned(onGround(m.xy, pose)), o = this.onRoad.hear(name, pts, { kind: m.kind, color: m.color, target: part(m.alpha) });
      if (m.kind === 'hatch') { o.pts = pts; hatching.push(o); }
    }
    for (const p of (msg.posts || []).slice(0, 80)) {
      if (!p || !(p.x > -20 && p.x < 150 && Math.abs(p.y) < 60 && p.height > 0 && p.height < 100 && sound(p.alpha))) continue;
      const o = this.standing.hear(p.id, onGround([p.x, p.y], pose), { striped: p.striped === true, target: part(p.alpha), tall: clamp(p.height, 0.2, 2) });
      o.height ??= new Follow(o.tall);
    }
    if (road) { this.toldAt = this.t; this.road(road, pose); }
    holdHatching(hatching, msg, road ? this.lines : null, pose, (x) => this.lines.along_(x));
    this.sides.observe(msg.sides, pose, msg.roadEnd !== undefined && msg.roadEnd !== 0 && !(msg.center?.length > 3));
  }
  moveMarks(dt, middle) {
    const out = [];
    for (const m of this.onRoad.all.values()) {
      let alpha = m.step(this.clock, dt); hatchingAt(m.held, dt, m.out, this.clock);
      let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
      for (let i = 0; i < m.out.length; i += 2) { const px = m.out[i], py = m.out[i + 1]; if (px < x0) x0 = px; if (px > x1) x1 = px; if (py < y0) y0 = py; if (py > y1) y1 = py; }
      if (m.kind === 'arrow') {
        const under = m.under || 0, near = x0 < FRONT_M + ARROW_AHEAD_M + (under > 0 ? 1 : 0) && Math.abs((y0 + y1) / 2 - middle((x0 + x1) / 2)) < ARROW_BESIDE_M;
        m.under = approach(under, near ? 1 : 0, dt, FADE_S); alpha *= 1 - easy(m.under);
      }
      if (alpha < 0.004 || x1 < Math.min(ROAD_NEAR_M, this.near) || x0 > SCENE_FAR_M) continue;
      out.push({ key: m.key, kind: m.kind, color: m.color, alpha: m.kind === 'hatch' ? alpha * HATCH : alpha, pts: m.out, x0, x1, y0, y1 });
    }
    this.onRoad.sweep();
    return out;
  }
  movePosts(dt) {
    const out = [];
    for (const p of this.standing.all.values()) {
      const alpha = p.step(this.clock, dt), [x, y] = p.out;
      if (alpha >= 0.004 && x > Math.min(ROAD_NEAR_M, this.near) && x < SCENE_FAR_M) out.push({ key: p.key, x, y, height: p.height.to(p.tall, 4, dt), striped: p.striped, alpha });
    }
    this.standing.sweep();
    return out.sort((a, b) => b.x - a.x);
  }
  /** The light stays where it is while we drive up to it. */
  shine(input, marks, view, t, dt, middle) {
    const { clock } = this, before = this.light.show, signal = this.light.update({ traffic: input.plan?.traffic ?? 0, observed: input.plan?.observed ?? 0, planAt: input.planAt, planMade: input.plan?.made, navi: input.navi ?? null, stopX: this.stopAhead(marks, view), modelStop: input.modelStop ?? null }, t, dt, clock.v);
    if (!signal) return null;
    if (before <= 0) { this.lightAt.jump(signal.forward); this.lightSide.jump(middle(signal.forward)); }
    const held = signal.forward <= 7 || signal.forward >= 60;
    signal.forward = this.lightAt.to(signal.forward, 2.5, dt, 14, held ? 0 : -clock.v);
    signal.lateral = this.lightSide.to(middle(Math.max(0, signal.forward)), 3, dt, 6); signal.show = easy(signal.show);
    return signal;
  }
}

export class FfsdMotion {
  constructor() {
    this.time = new CommaTime(); this.clock = new EgoClock(); this.paint = new SteadyPaint(this.clock); this.tracks = new Tracks(); this.way = new Way(); this.stop = new WayStop(); this.quiet = new PrettySmoother();
    this.t = null; this.heard = { cs: 0, md: 0, rs: 0, others: 0 }; this.leadAt = -99; this.signed = false; this.marks = null; this.takenAt = 0;
  }
  reach(near) { this.paint.reach(near); }
  reset() { this.seen = { way: [], changing: false }; this.clock.reset(); this.paint.reset(); this.tracks.reset(); this.way = new Way(); this.stop = new WayStop(); this.heard = { cs: 0, md: 0, rs: 0, others: 0 }; }

  /** The roadMarks that count now, or null. This is the one place where that is decided: what is not drawn does not tell how we go either. */
  marksNow({ marks, marksAt } = {}, t) {
    if (!marksFresh(marks, marksAt, t)) return null;
    if (marks !== this.marks) {
      const eof = finite(marks.timestampEof) * 1e-9;
      this.time.hear(finite(marks.madeAt) * 1e-9 || eof, marksAt);
      this.marks = marks; this.takenAt = this.time.ours(eof, marksAt);
    }
    return t - this.takenAt < PICTURE_MAX_S ? marks : null;
  }

  /** Whom the Jetson has seen in a picture that has not been told of yet: { at, all }, or null. */
  others(marks, t) {
    const eof = othersSeenAt(marks) * 1e-9;
    if (!(eof > 0) || eof === this.heard.others) return null;
    this.heard.others = eof;
    return { at: Math.min(t, this.time.ours(eof, this.takenAt)), all: soundOthers(marks.others) };
  }

  /** Once a drawn frame. input: prettyInput's; st: LiveState; types: the kinds of line the stock camera tells. */
  update(input, st, t, types = null) {
    if (this.t !== null && (t < this.t || t - this.t > 1)) this.reset();
    st.seen ||= [];
    const { clock, time, heard } = this, { told, md } = st, first = this.t === null, before = this.t;
    this.t = t;
    // our own way first: everything else lies on it
    const moved = told.cs.n !== heard.cs, pictured = md && told.md.n !== heard.md;
    if (moved) time.hear(told.cs.made, told.cs.at);
    const movedAt = time.ours(told.cs.made, told.cs.at - CS_LATE_S), modelAt = md ? time.ours(md.eof, told.md.at - MODEL_LATE_S) : t;
    if (pictured) time.hear(told.md.made, told.md.at);
    const marks = this.marksNow(input.road, t);
    if (moved) {
      heard.cs = told.cs.n;
      const way = this.forth(st.cs, marks ? finite(marks.speed) : 0);
      clock.hearSpeed(movedAt, way * st.cs.v, way * st.cs.a); clock.hearWheel(movedAt, st.cs.sa);
    }
    if (pictured && md.turn) clock.hearTurn(modelAt, md.turn.rates, md.turn.times);
    if (marks && marks !== this.paint.msg) { clock.hearGround(this.takenAt, finite(marks.speed, NaN)); if (!md?.turn) clock.hearTurn(this.takenAt, finite(marks.yawRate)); }
    clock.advance(t);
    const dt = first ? 0 : t - before;
    // words, blinkers, alerts and the like as in pretty mode
    const view = this.quiet.update({ ...input, lanes: [], leftEdge: [], rightEdge: [], path: [], cars: [], edgeStds: null }, t);
    const live = md && t - st.rx.model < 1.5, along = live ? steadyPath(pathOf(md.path)) : [];
    if (pictured) heard.md = told.md.n;
    // (one that ends near ahead of us because we stop may point anywhere: the last one stays; not where it ends there because it turns off)
    if (live && pictured && along.length > 1 && (along[along.length - 1][0] > WAY_LEAST_M || turnsOff(along, Math.abs(clock.v) < 0.5) || !this.way.now)) this.way.hear(along, clock.at(modelAt), clock);
    if (!live || pictured) this.seen = { way: along, changing: live && !!md.change };      // (a picture that counts for nothing does not turn the camera)
    view.modelAt = modelAt; view.way = this.seen.way; view.changing = this.seen.changing; view.path = PATH_AT.map((x, k) => [x, this.way.y[k]]);
    const { road, roads } = this.paint.step(input.road || {}, marks, this.takenAt, st, types, view, t, dt), lines = road?.lines || null;
    view.road = road; view.roads = roads;
    // the cars; where radarState tells of nobody, or does not come, it is the model that says whom we follow: with each of its pictures, no
    // matter how often a radarState comes meanwhile
    const radar = told.rs.n !== heard.rs, byModel = !!input.lead?.model || t - told.rs.at >= RADAR_STALE_S; heard.rs = told.rs.n;
    if (byModel ? live && pictured : radar) this.follow(input, byModel ? time.ours(told.md.made, told.md.at - CS_LATE_S) : time.ours(told.rs.made, told.rs.at - CS_LATE_S), t);
    else if (byModel && radar && t - this.leadAt > 0.5) this.tracks.nobody();
    const beside = live ? (input.bsmCars || []).map((b) => ({ key: b.key, side: b.side, forward: b.forward, lamp: b.lamp, window: b.window })) : [];
    if (!live) st.seen.length = 0;
    view.cars = this.tracks.update(st.seen, clock, t, beside, lines, input.bsm || [false, false], this.others(marks, t));
    for (const b of input.bsmCars || []) b.key = this.tracks.named(b.key);
    const lead = view.cars.find((c) => c.lead);
    if (lead) view.lead = { forward: Math.max(0, lead.forward - 1.6), lateral: lead.lateral, speedKph: lead.speed * 3.6, radar: !!input.leadRadar, opacity: lead.opacity }; else view.lead = null;
    // our way ends behind the car we follow
    const ahead = lead && Math.abs(lead.lateral - (lateralAt(view.path, Math.max(0, lead.forward)) ?? 0)) < 2 ? { forward: lead.forward, speed: lead.speed - clock.v } : null;
    const way = this.way.step(clock, dt, input.engaged && along.length > 1, input.pathEnd, ahead);
    view.path = way.path; view.pathOpacity = way.opacity; view.pathEnd = way.end; view.pathStop = this.stop.step(lines?.bar || null, way.path, this.way.turns, dt, clock.v); view.travel = clock.s; view.speed = clock.v; view.turning = clock.w; view.lanes = []; view.edges = []; view.leftEdge = []; view.rightEdge = [];
    return view;
  }
  /** Whom we follow: what radarState says, or the model where that says nothing (told at `at`). One that is only kept for a moment is
   * nothing new: its track goes on by itself. */
  follow(input, at, t) {
    const lead = input.lead;
    if (!lead) { if (t - this.leadAt > 0.5) this.tracks.nobody(); return; }
    this.leadAt = t;
    if (lead.held) this.tracks.hold(at); else this.tracks.follow({ x: lead.forward + 1.6, y: lead.lateral, speed: lead.speed, radar: lead.radar }, at, this.clock, t);
  }
  /** -1 where our wheels tell how fast but not that it is backward (GM's do tell): the road says it (`ground`: how fast we go over it,
   * 0 unknown), else the gear. */
  forth({ v, gear }, ground) {
    if (v < BACKWARD_MPS) this.signed = true;
    if (this.signed || !(v > 0)) return 1;
    return (Math.abs(ground) > CREEP_MPS ? ground < 0 : gear === 'R') ? -1 : 1;
  }
}
function pathOf(xy) {
  const out = [];
  for (let i = 0; i < (xy?.[0]?.length || 0); i++) if (Number.isFinite(xy[0][i]) && Number.isFinite(xy[1][i]) && xy[0][i] >= 0 && xy[0][i] <= 110) out.push([xy[0][i], xy[1][i]]);
  return out;
}
