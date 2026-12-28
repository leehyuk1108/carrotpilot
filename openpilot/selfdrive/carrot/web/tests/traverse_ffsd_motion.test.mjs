// HLV mode's motion: one clock, one road on the ground, and the shutter's blur (ffsd_motion.js, ffsd_clock.js, ffsd_lines.js, ffsd_tracks.js, ffsd_blur.js)
import assert from "node:assert/strict";
import test from "node:test";

import { prettyInput } from "../src/features/drive/contents/traverse_live/pretty_view.js";
import { DASH_GLSL, dashAlpha, dashSoft, dashWide, edgeSoft, sweep, tailOf } from "../src/features/drive/contents/traverse_live/ffsd_blur.js";
import { CommaTime, EgoClock } from "../src/features/drive/contents/traverse_live/ffsd_clock.js";
import { curveThrough, rounded } from "../src/features/drive/contents/traverse_live/ffsd_lines.js";
import { AutoView, curveAhead } from "../src/features/drive/contents/traverse_live/ffsd_camera.js";
import { ffsdLayout } from "../src/features/drive/contents/traverse_live/ffsd_layout.js";
import { FFSD_SHAPE } from "../src/features/drive/contents/traverse_live/ffsd_look.js";
import { FfsdMotion } from "../src/features/drive/contents/traverse_live/ffsd_motion.js";
import { BsmCars } from "../src/features/drive/contents/traverse_live/bsm_cars.js";
import { Tracks } from "../src/features/drive/contents/traverse_live/ffsd_tracks.js";
import { eventTime } from "../src/features/drive/contents/traverse_live/link.js";
import { changeOf } from "../src/features/drive/contents/traverse_live/lane_change.js";
import { LaneKeeper } from "../src/features/drive/contents/traverse_live/pretty_change.js";
import { RoadPaint } from "../src/features/drive/contents/traverse_live/pretty_marks.js";
import { PrettySmoother, lateralAt } from "../src/features/drive/contents/traverse_live/pretty_model.js";
import { LiveState } from "../src/features/drive/contents/traverse_live/state.js";
import "../js/realtime/raw_capnp.js";

const near = (a, b, e = 1e-6) => Math.abs(a - b) <= e, FPS = 60;
const XS = Array.from({ length: 33 }, (_, i) => 192 * (i / 32) ** 2), line = (y) => ({ x: XS, y: XS.map((x) => (typeof y === "function" ? y(x) : y)) });
const LINES = [-1, 0, 1, 2, 3].map((place) => ({ place, style: "dashed", color: "white", alpha: 1, edge: false }));
/** Drives for `seconds`: messages every 0.05 or 0.1 s, a picture 60 times a second. told(t): what roadMarks says besides, or null for none;
 * car(t): the same for carState; silent(t): the services that do not come then; also(st, now, t): what comes besides; stamped: carState
 * tells when it was sent; bsm: what is kept of the cars beside us. */
function drive(seconds, { v = 15, told = () => ({}), model = () => ({}), car = () => ({}), late = () => 0, each = () => {}, silent = () => [], also = () => {}, types = () => [2, 2, 2, 1], stamped = false, bsm = null } = {}) {
  const st = new LiveState(), motion = new FfsdMotion(), due = [], memo = {};
  let next = 0;
  for (let i = 0; i <= seconds * FPS; i++) {
    const t = 50 + i / FPS;
    for (; 50 + next * 0.05 <= t; next++) {
      const at = 50 + next * 0.05, marks = next % 2 ? null : told(at - 50);
      due.push([at + late(next), (now) => {
        const off = silent(at - 50), says = (name, tell) => { if (!off.includes(name)) tell(); };
        says("carState", () => st.onCarState({ vEgo: v, vEgoCluster: v, gearShifter: "drive", cruiseState: { enabled: true }, ...car(at - 50) }, now, stamped ? at : 0));
        says("carControl", () => st.onCarControl({ latActive: true, longActive: true }, now)); says("selfdriveState", () => st.onSelfdrive({ enabled: true }, now));
        says("modelV2", () => st.onModel({ laneLines: [-5.1, -1.7, 1.7, 5.1].map(line), laneLineProbs: [0.9, 0.9, 0.9, 0.9], roadEdges: [line(-8), line(8)], position: line(0), ...model(at - 50) }, now));
        also(st, now, at - 50);
        if (marks) st.onRoadMarks({ valid: true, timestampEof: at * 1e9, speed: v, yawRate: 0, marks: [], posts: [], laneCount: 4, laneIndex: 2, laneWidth: 3.4, center: [-10, 0, 0, 0, 50, 0, 100, 0], open: [], lines: LINES, ...marks }, now);
      }]);
    }
    while (due.length && due[0][0] <= t) due.shift()[1](t);
    st.advance(t);
    const kinds = types(t - 50), input = prettyInput(st, t, kinds, 0, memo, bsm), view = motion.update(input, st, t, kinds);
    each(view, t - 50, motion, input, st);
  }
}

/** The same drive on both screens: each(pretty mode's view, HLV mode's, t). */
function both(seconds, { each, types = () => [2, 2, 2, 1], ...over }) {
  const smoother = new PrettySmoother(), keeper = new LaneKeeper(), paint = new RoadPaint();
  drive(seconds, { ...over, types, each: (view, t, _, input, st) => { const pretty = smoother.update(keeper.update(input, st, 50 + t, types(t)), 50 + t); pretty.road = paint.update(input.road, pretty, 50 + t); each(pretty, view, t); } });
}

test("a dash is whole only in its middle; the paint is all still there, however long the shutter is open", () => {
  assert.deepEqual([0, 14, 22, 28, 60].map((v) => Math.round(dashSoft(v) * 100) / 100), [0.9, 1.47, 2.04, 2.4, 2.4]);
  const { length, period } = FFSD_SHAPE.dark.dash;
  for (const soft of [0.9, 2.4, 7, 40]) {
    let sum = 0, step = 0, was = dashAlpha(0, soft, length, period);
    for (let i = 1; i <= 6400; i++) { const a = dashAlpha(i / 1000, soft, length, period); sum += a / 1000; step = Math.max(step, Math.abs(a - was)); was = a; }
    assert.ok(near(sum, length, 0.01), `${soft}: ${sum} m of paint`); assert.ok(step < 0.0025, "no edge");
  }
  assert.ok(near(dashAlpha(0, 2, length, period), 0.5) && dashAlpha(2, 2, length, period) === 1 && dashAlpha(5.2, 2, length, period) === 0 && near(dashAlpha(-0.3, 2, length, period), dashAlpha(6.1, 2, length, period), 1e-9));
  assert.ok(near(dashWide(0), 0.35) && dashWide(1) === 1);
  assert.match(DASH_GLSL(length, period), /mod\(s, 6\.4000\)/);
  assert.ok(edgeSoft(0) === 0.25 && edgeSoft(100) === 1.2 && edgeSoft(14) > 0.9);
  assert.ok(tailOf(3).alpha === 0 && tailOf(-20).alpha === 0.25 && tailOf(-60).long === 1.5);
});

test("an outline through the shutter: as much of it as before, soft in front and behind only", () => {
  for (const [pts, area] of [[[0, 0, 4, 0, 4, 0.5, 0, 0.5], 2], [[0, 0, 3, 1, 0, 2], 3], [[0, 0, 0.3, 0, 0.3, 5, 0, 5], 1.5]]) for (const soft of [0.25, 1.2]) {
    let sum = 0, last = null, most = 0;
    sweep(pts, soft, (x0, x1, y0, y1, a0, a1, first) => {
      if (!first) for (let i = 0; i < 20; i++) { const f = (i + 0.5) / 20, mix = (p, q) => p + (q - p) * f; sum += (mix(x0, x1) - mix(last[0], last[1])) * (mix(a0, a1) + mix(last[2], last[3])) / 2 * (y1 - y0) / 20; }
      last = [x0, x1, a0, a1]; most = Math.max(most, a0, a1);
    });
    assert.ok(near(sum, area, 0.12 * area), `${sum} of ${area}`); assert.ok(most <= 1);
  }
});

test("the comma's own time of a message is read where it is, and a message without one still counts", () => {
  const event = new DataView(new ArrayBuffer(40)); event.setUint32(4, 4, true); event.setUint32(12, 2, true); event.setBigUint64(16, 1234500000000n, true);
  assert.ok(near(eventTime(new Uint8Array(event.buffer)), 1234.5));
  for (const n of [0, 1, 15, 23]) assert.equal(eventTime(new Uint8Array(n)), 0);
  assert.equal(eventTime(new Uint8Array(40).fill(255)), 0);
});

test("our own way does not jump although the messages come unevenly", () => {
  const clock = new EgoClock(); let next = 0, was = null, least = 9, most = 0, seed = 7;
  const chance = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
  for (let i = 0; i <= 8 * FPS; i++) {
    const t = i / FPS, speed = (at) => 12 + 2 * Math.sin(at);
    while (next * 0.05 + 0.04 * chance() <= t && next * 0.05 <= t) { clock.hearSpeed(next * 0.05, speed(next * 0.05), 2 * Math.cos(next * 0.05)); next++; }
    clock.advance(t);
    if (t > 1) { const off = (clock.s - was) * FPS / speed(t - 0.5 / FPS); least = Math.min(least, off); most = Math.max(most, off); }
    was = clock.s;
  }
  assert.ok(least > 0.98 && most < 1.02, `${least} to ${most} of the real speed`);
});

test("every dash lies still on the ground and comes at our speed, the light with it", () => {
  let was = null, worst = 0, seen = 0;
  drive(6, { v: 20, late: (n) => [0, 0.03, 0.01, 0.045][n % 4], each: ({ road }, t) => {
    const lines = road?.lines, now = new Map();
    if (lines) for (let i = 0; i < lines.dashes; i += 3) if (lines.dash[i] > -5 && lines.dash[i] < 60) now.set(lines.dashNumber(i), lines.dash[i]);
    if (t > 2) for (const [n, x] of now) if (was.has(n)) { seen++; worst = Math.max(worst, Math.abs((was.get(n) - x) * FPS - 20)); }
    was = now;
  } });
  assert.ok(seen > 1000 && worst < 0.4, `${worst} m/s off`);
});

test("a line that is no longer told goes within half a second, never in one frame, and comes the same way", () => {
  const at = []; let was = 1, most = 0;
  drive(7, { told: (t) => ({ lines: t > 3 && t < 5 ? LINES.slice(0, 4) : LINES }), each: ({ road }, t) => {
    const o = road?.lines?.tracks.find((k) => k.place === 3), a = o ? o.alpha : 0;
    if (t > 2) { most = Math.max(most, Math.abs(a - was)); at.push([t, a]); }
    was = a;
  } });
  const when = (t) => at.find(([s]) => s >= t)[1];
  assert.ok(when(2.9) === 1 && when(3.9) === 0 && when(5.9) === 1); assert.ok(most <= 0.12, `${most} in one frame`);
});

test("without a Jetson the model's lines carry the road, and a Jetson's takes over without a gap", () => {
  let least = 9;
  drive(7, { told: (t) => (t > 3 ? {} : null), each: ({ road, roads }, t) => {
    if (t < 1.5) return;
    least = Math.min(least, roads.reduce((sum, { w }) => sum + w, 0)); assert.ok(near(road.lines.offset(0), -1.7, 0.05) && near(road.lines.offset(1), 1.7, 0.05));
    if (t < 3) assert.equal(road.strip ?? null, null);
  } });
  assert.ok(least > 0.7, `${least}`);
});

test("messages that swing hardly move the road near us, and nothing in one go", () => {
  let least = 9, most = -9, step = 0, was = null;
  drive(8, { told: (t) => { const y = (Math.round(t * 10) % 4 < 2 ? 0.12 : -0.12); return { center: [-10, y, 0, y, 50, 8 * y, 100, 16 * y] }; }, each: ({ road }, t) => {
    if (t < 3) return;
    const y = road.lines.at(road.lines.lat, 15), far = road.lines.at(road.lines.lat, 60); least = Math.min(least, y); most = Math.max(most, y);
    if (was !== null) step = Math.max(step, Math.abs(far - was)); was = far;
  } });
  assert.ok(most - least < 0.12, `${most - least} m at 15 m`); assert.ok(step < 0.05, `${step} m in one frame at 60 m`);
});

test("the bend through a road's end has one bow", () => {
  assert.ok(curveThrough(Array.from({ length: 11 }, (_, i) => 2 + 3 * (i / 10) - 4 * (i / 10) ** 2)).every((v, i) => near(v, [2, 3, -4][i], 1e-9)));
});

test("a car, a lorry, a motorcycle, a person: what the camera calls them for longer than a moment; one that is lost for a moment goes on", () => {
  const run = (kinds, seconds, look) => {
    let next = 0;
    drive(seconds, { v: 0, each: (view, t, { tracks, clock }) => {
      while (next * 0.04 <= t) { const s = next++ * 0.04, one = kinds(s); if (one) tracks.camera([{ id: 5, x: 12, y: -3 + 1.2 * s, w: 2.5, oncoming: false, ...one }], 50 + t, clock, 50 + t); }
      look(view.cars, t);
    } });
  };
  // one wrong word is not heeded, and a change melts over
  let names = [];
  run((s) => ({ kind: s > 1.5 && s < 1.8 ? "truck" : s > 2.5 ? "truck" : "car", y: -3 }), 4.5, (cars, t) => { if (t > 1) names.push([t, cars.map((c) => c.kind).join("+")]); });
  const first = names.find(([, k]) => k.includes("truck")); assert.ok(first[0] > 3 && first[0] < 3.4, `${first}`);
  assert.ok(names.some(([, k]) => k === "car+truck" || k === "truck+car") && names.at(-1)[1] === "truck");
  // a person walks on although the camera loses them for 0.4 s
  let was = null, worst = 0, gone = 0;
  run((s) => (s > 2 && s < 2.4 ? null : { kind: "ped", w: 0.6 }), 3.2, (cars, t) => {
    const one = cars.find((c) => c.kind === "ped");
    if (t < 1) return;
    if (!one || one.opacity < 0.99) { gone++; was = null; return; }
    if (was !== null) worst = Math.max(worst, Math.abs((one.lateral - was) * FPS - 1.2)); was = one.lateral;
  });
  assert.ok(!gone && worst < 0.6, `${gone} frames gone, ${worst} m/s off`);
});

test("people and motorcycles the camera names are drawn up to 14 m to the side, thinner over the last 2 m; cars, and what only the radar sees, up to 9 m", () => {
  const cross = (kind, radar = false) => {      // from 17 m to the right to 5 m and back out again, 2 m a second
    const seen = [], side = (t) => 5 + 2 * Math.abs(t - 6); let next = 0;
    drive(12, { v: 0, each: (view, t, { tracks, clock }) => {
      while (next * 0.04 <= t) { const y = side(next++ * 0.04); if (radar) tracks.radar([{ id: 5, x: 12, y, rate: 0, dyn: 1, sure: true, kind }], 50 + t, clock, 50 + t); else tracks.camera([{ id: 5, x: 12, y, w: kind === "car" ? 2 : 0.6, kind, oncoming: false }], 50 + t, clock, 50 + t); }
      const one = view.cars[0]; seen.push(one ? { y: Math.abs(one.lateral), a: one.opacity } : { y: 99, a: 0 });
    } });
    return seen;
  };
  for (const kind of ["ped", "moto"]) {
    const seen = cross(kind); let step = 0;
    for (let i = 1; i < seen.length; i++) step = Math.max(step, Math.abs(seen[i].a - seen[i - 1].a));
    assert.ok(step < 0.1, `${kind}: ${step} in one frame`);
    assert.ok(seen.some((o) => o.y > 11 && o.y < 12 && o.a > 0.95) && seen.some((o) => o.y > 13 && o.y < 13.8 && o.a > 0 && o.a < 0.4), kind);
    assert.ok(seen.every((o) => o.y < 14 || o.a === 0));
  }
  const car = cross("car"); assert.ok(car.some((o) => o.y < 8 && o.a > 0.95) && car.every((o) => o.y > 98 || o.y < 11.3));      // (9 m, 1.5 m before it is let go, and 0.7 m while it fades)
  assert.ok(cross("car", true).every((o) => o.a === 0), "what stands and only the radar sees is nobody");
});

test("our way is one even curve, a place every half metre, also when the model's points are uneven", () => {
  const R = 16, arc = (v) => R - Math.sqrt(R * R - v * v), xs = Array.from({ length: 14 }, (_, i) => i);
  for (const rough of [0, 0.03]) {      // (3 cm to either side by turns: that alone bends it by 0.12 to and fro)
    const { m, x, y, s } = rounded(xs.map((v) => [v, arc(v) + rough * (v % 2 ? 1 : -1)]), 0.5, 8), bends = [];
    for (let k = 1; k < m; k++) {
      const d = Math.hypot(x[k] - x[k - 1], y[k] - y[k - 1]);
      assert.ok(k === m - 1 || near(d, 0.5, 1e-3), `${d}`); assert.ok(near(y[k], arc(x[k]), 0.06), `${x[k]}: ${y[k]} ${arc(x[k])}`); bends.push((Math.asin(s[k]) - Math.asin(s[k - 1])) / d);
    }
    for (let k = 0; k < bends.length - 1; k++) assert.ok(near(bends[k], 1 / R, 0.02) && (!k || Math.abs(bends[k] - bends[k - 1]) < 0.01), `${rough}: ${bends.map((v) => v.toFixed(3))}`);
    assert.ok(x[0] === 0.5 && near(x[m - 1], 8));
  }
});

test("the metre of the picture is learned while we speed up too", () => {
  const clock = new EgoClock(); let v = 4;
  for (let i = 0; i <= 60; i++) { const t = i * 0.05, a = 3; v = 4 + a * t; clock.hearSpeed(t, v, a); if (!i) clock.hearTurn(0, 0); clock.advance(t + 0.01); if (i > 3 && i % 2) clock.hearGround(t - 0.1, 0.9 * (v - 0.1 * a)); }
  assert.ok(near(clock.v / v, 0.9, 0.015), `${clock.v / v}`);
});

test("where the road is flat a dash thins out too", () => {
  let lines = null; drive(3, { v: 14, each: ({ road }) => { lines = road?.lines; } });
  lines.shape = FFSD_SHAPE.dark;
  const vp = ffsdLayout(1170, 540, { cards: 1 }).scene, dashes = [];
  lines.brush(vp, { off: 1.7, dashed: true }, 14, (m) => dashes.push({ a: Array.from(lines.pa.slice(0, m)), w: Array.from(lines.ph.slice(0, m)), y: Array.from(lines.py.slice(0, m)) }));
  const one = dashes.find(({ a }) => a[0] < 0.01 && a.at(-1) < 0.01);
  assert.ok(dashes.length > 10 && one && Math.max(...one.a) > 0.99, "nothing at its ends, whole in the middle");
  assert.ok(one.w[0] < 0.6 * Math.max(...one.w)); assert.ok(one.y.every((y, i) => !i || y < one.y[i - 1]), "the nearest first");
  let solid = 0; lines.brush(vp, { off: 1.7, dashed: false }, 14, (m) => { solid++; assert.ok(lines.pa[5] > 0.99 && m > 20); }); assert.equal(solid, 1);
});

// (ad: what the last message said of each place, NaN where it said nothing)
const plainly = (view) => { const bad = []; const look = (o, at, deep) => { if (typeof o === "number") { if (Number.isNaN(o)) bad.push(at); } else if (o && typeof o === "object" && deep < 7) for (const k of Object.keys(o)) if (k !== "ad") look(o[k], `${at}.${k}`, deep + 1); }; look({ road: view.road, roads: view.roads, cars: view.cars, path: view.path, speed: view.speed, travel: view.travel }, "view", 0); return bad; };

test("in reverse the road goes the other way, evenly, and nothing stops or is lost", () => {
  let was = null, worst = 0, seen = 0, first = null, last = null; const corner = [];
  drive(8, { v: -2, told: (t) => ({ speed: -2, marks: [{ id: 1, kind: "stopLine", color: "white", alpha: 1, xy: [4 + 2 * t, -1.7, 4.4 + 2 * t, -1.7, 4.4 + 2 * t, 1.7, 4 + 2 * t, 1.7] }] }), each: (view, t) => {
    const lines = view.road?.lines, now = new Map();
    assert.deepEqual(plainly(view), []);
    if (t < 2) return;
    assert.ok(lines && near(view.speed, -2, 0.05), `${view.speed}`);
    for (let i = 0; i < lines.dashes; i += 3) if (lines.dash[i] > -8 && lines.dash[i] < 50) now.set(lines.dashNumber(i), lines.dash[i]);
    assert.ok(now.size >= 7);
    if (was) for (const [n, x] of now) if (was.has(n)) { seen++; worst = Math.max(worst, Math.abs((x - was.get(n)) * FPS - 2)); }
    was = now; first ??= view.travel; last = view.travel; corner.push(view.road.marks[0].pts[0]);
  } });
  assert.ok(seen > 2000 && worst < 0.2, `${worst} m/s off`);
  assert.ok(near(last - first, -12, 0.1), "driven backwards"); assert.ok(near(corner.at(-1) - corner[0], 12, 0.3), "what is painted goes with it");
});

test("braking ends where we stand: only a message turns us round", () => {
  const clock = new EgoClock(); clock.hearSpeed(0, 0.5, -3); clock.hearTurn(0, 0); clock.advance(0.1); clock.advance(0.5);
  assert.equal(clock.speedAt(0.5), 0); assert.ok(clock.v > -0.01);
  clock.hearSpeed(0.5, -0.4, 3); assert.ok(clock.speedAt(0.55) < 0); assert.equal(clock.speedAt(0.9), 0);
});

test("the kerb opens as the messages open it and ends at the corners that are drawn, also when a message has them elsewhere", () => {
  const X = (t) => 70 - 10 * t, side = (t, x) => { const n = X(t) + x, y = -8; return { id: 5, alpha: Math.min(1, Math.max(0, (t - 1) * 2)), near: [n, y, n, y - 3, n, y - 9, n, y - 40], far: [n + 12, y, n + 12, y - 3, n + 12, y - 9, n + 12, y - 40], centerLine: false }; };
  let miss = 0, wide = 0, step = 0, was = null, count = 0;
  drive(5, { v: 10, told: (t) => {
    const x = t > 3 ? 1.8 : 0, o = side(t, x), half = 6 * o.alpha, mid = X(t) + x + 6, edge = Array(4).fill(8);
    return { leftEdge: edge, rightEdge: edge, leftEdgeAlpha: Array(4).fill(1), rightEdgeAlpha: Array(4).fill(1), sides: o.alpha > 0 ? [o] : [], leftOpen: o.alpha > 0 ? [mid - half, mid + half] : [], rightOpen: [] };
  }, each: ({ road }, t) => {
    const gap = road?.lines?.rims[0].gapsNow[0], o = road?.sides?.[0];
    if (gap && t > 1.2 && t < 1.6) wide = Math.max(wide, Math.abs(gap.b - gap.a - 24 * Math.max(0, t - 1.1)));
    if (gap && was) step = Math.max(step, Math.abs((was - gap.a) * FPS - 10));
    was = gap ? gap.a : null;
    if (gap && o && t > 2 && !(t > 3 && t < 3.8)) { count++; miss = Math.max(miss, Math.hypot(gap.a - o.near.x[0], gap.b - o.far.x[0])); }
  } });
  assert.ok(count > 130 && miss < 0.15, `${miss} m from the corner`); assert.ok(wide < 2.6, `${wide} m behind the message`); assert.ok(step < 31, `${step}`);
});

test("our road stays at its end when we have gone past it", () => {
  const out = [];
  drive(4, { v: 10, told: (t) => { const end = 25 - 10 * t; return { roadEnd: Math.abs(end) < 0.01 ? 0.01 : end, open: [end, 1000], leftOpen: [end, 1000], rightOpen: [end, 1000] }; }, each: (view, t) => { assert.deepEqual(plainly(view), []); const l = view.road?.lines; if (t > 1) out.push([t, l.gaps.ends[0]?.a, l.end?.w ?? 0]); } });
  assert.ok(out.every(([t, a]) => near(a, 25 - 10 * t, 0.3)), "the end lies still on the ground");
  assert.ok(near(out[0][2], 1, 0.01) && out.at(-1)[2] === 0, "and our own way goes on once we are over it");
});

// ---------- what goes wrong ----------
/** Everything that is drawn of the road, our car and the cars, as numbers. */
const picture = ({ road, cars, path, travel, speed }) => [travel, speed, ...path.flat(), ...cars.flatMap((c) => [c.forward, c.lateral, c.opacity]),
  ...(road?.lines ? [road.lines.show, ...road.lines.tracks.flatMap((o) => [o.place, o.alpha]), ...[0, 15, 60].map((x) => road.lines.at(road.lines.lat, x)), ...road.lines.rims.flatMap((rim) => [rim.show, road.lines.at(rim.dist, 20)])] : [])];
const at = (t, when) => Math.abs(t - when) < 0.01, once = (bad) => (t) => (at(t, 2) ? bad : {});
const RIMS = { leftEdge: [5, 5, 5, 5], leftEdgeAlpha: [1, 1, 1, 1], rightEdge: [8, 8, 8, 8], rightEdgeAlpha: [1, 1, 1, 1] };

test("a message with numbers that cannot be is dropped whole: all goes on as if it had not come", () => {
  const run = (over) => { const seen = []; drive(4, { told: () => RIMS, ...over, each: (view, t) => { if (t > 1.9) seen.push(picture(view)); } }); return seen; };
  const marks = (bad) => ({ told: (t) => (bad && at(t, 2) ? { ...RIMS, ...bad } : at(t, 2) ? null : RIMS) }), without = run(marks(null));
  assert.ok(without.every((row) => row.every(Number.isFinite)), "all are numbers"); assert.ok(without[0].length > 40, `${without[0].length}`);
  for (const [name, bad] of Object.entries({
    "a wall at a millimetre": { center: [1, 0, 2, 1e17] }, "two points in one": { center: [1, 0, 1 + 2 ** -20, 1, 50, 0] }, "backwards": { center: [0, 0, 50, 0, 40, 0, 100, 0] },
    "an odd number of them": { center: [0, 0, 50] }, "no number in the middle": { center: [-10, 0, 0, NaN, 50, 0, 100, 0] }, "no number in a kerb": { leftEdge: [5, NaN, 5, 5] },
    "a kerb without end": { rightEdge: [8, 8, Infinity, 8] }, "no number in how sure": { leftEdgeAlpha: [1, NaN, 1, 1] }, "faster than anything": { speed: 1e9 }, "no speed": { speed: NaN }, "a spinning top": { yawRate: 40 },
  })) assert.deepEqual(run(marks(bad)), without, name);
  for (const bad of [{ vEgo: 1e9 }, { vEgo: NaN }, { steeringAngleDeg: 1e9 }]) assert.deepEqual(run({ car: once(bad) }), run({ silent: (t) => (at(t, 2) ? ["carState"] : []) }), JSON.stringify(bad));
  const far = { x: XS, y: XS.map(() => 1e17) };
  for (const bad of [{ laneLines: [far, far, far, far] }, { position: far }, { roadEdges: [far, far] }]) assert.deepEqual(run({ told: () => null, model: once(bad) }), run({ told: () => null, silent: (t) => (at(t, 2) ? ["modelV2"] : []) }));
});

test("also when it would be the first of a road", () => {
  const run = (bad) => { const seen = []; drive(4, { told: (t) => (at(t, 2) ? bad : t > 2 ? RIMS : null), model: () => ({ laneLineProbs: [0, 0, 0, 0], position: { x: [0, 1, 2, 3], y: [0, 0, 0, 0] } }), each: (view) => seen.push(picture(view)) }); return seen; };
  for (const center of [[1, 0, 2, 1e17], [1, 0, 1 + 2 ** -20, 1, 50, 0]]) assert.deepEqual(run({ center }), run(null));
});

test("a plan of our turn whose times stand still is none", () => {
  let least = 9;
  drive(3, { v: 10, model: (t) => ({ timestampEof: (50 + t - 0.1) * 1e9, orientationRate: at(t, 1) ? { t: [0, 0], z: [0, 0] } : { t: [0, 0.5, 1], z: [0, 0, 0] } }), each: (view, t, { clock }) => {
    assert.ok(picture(view).every(Number.isFinite) && [clock.x, clock.y, clock.h].every(Number.isFinite), `${t}`);
    if (t > 1) least = Math.min(least, view.road.lines.show);
  } });
  assert.equal(least, 1);
  for (const [rates, times] of [[[0, 0], [0, 0]], [[0, NaN], [0, 1]], [[0, 0], [0, NaN]], [[0], [0]], [[0, 9], [0, 1]]]) { const clock = new EgoClock(); clock.hearTurn(1, rates, times); assert.equal(clock.turn, null); }
  // and of points that are none there is no curve
  for (const points of [[[0, 0], [NaN, 1], [5, 0]], [[0, 0], [5, Infinity]], [[0, 0], [0, 1], [5, 0]], [[0, 0]]]) assert.equal(rounded(points, 0, 50).m, 0);
  assert.ok(rounded([[0, 0], [0.001, 900], [50, 0]], 0, 50).m < 5000 && rounded([[0, 0], [50, 0]], 0, Infinity).m === 0);
});

test("the model's lanes may turn off as sharply as they like: every line has an end", () => {
  const xs = [0, 5, 10, 15, 20, 25, 30], ys = [0, 0, 0, 1, 5, 20, 35], lane = (off) => ({ x: xs, y: ys.map((y) => y + off) });
  let frames = 0, most = 0;
  drive(2, { told: () => null, types: () => [2, 2, 2, 2], model: () => ({ laneLines: [-5.1, -1.7, 1.7, 5.1].map(lane), laneLineProbs: [0.95, 0.95, 0.95, 0.95], position: lane(0) }), each: ({ road }) => {
    const lines = road?.lines; if (!lines) return;
    let asked = 0, dashes = 0; const ahead = lines.ahead; lines.ahead = function (s) { assert.ok(++asked < 5000, "it goes on for ever"); return ahead.call(this, s); };
    for (const o of lines.paints()) lines.brush(ffsdLayout(1170, 540).scene, o, 15, () => { dashes++; });
    delete lines.ahead; frames++; most = Math.max(most, dashes);
  } });
  assert.ok(frames > 60 && most > 8 && most < 100, `${frames} frames, ${most} dashes`);
});

test("who is seen through our window stands beside us without the red of the blind spot lamp", () => {
  const run = (lamp) => { let last; drive(3, { bsm: { cars: new BsmCars(), hist: new Map() }, told: (t) => ({ besideEof: (50 + t - 0.1) * 1e9, leftBeside: true, rightBeside: false }),
    also: (st, now) => { if (lamp) st.onCanFrames([{ bus: 0, addr: 0x142, age: 0, d: new Uint8Array([0x40, 0, 0, 0, 0x80, 0, 0, 0]) }], now); }, each: (view) => { last = view.cars.filter((c) => c.opacity > 0.9); } }); return last; };
  const [seen, ...more] = run(false), [lit] = run(true);
  assert.ok(seen && !more.length && seen.lateral < -2.5 && seen.forward < 0, JSON.stringify(seen)); assert.equal(seen.glow, 0);
  assert.ok(lit?.glow > 0.9, "the lamp's is red");
});

test("a car farther ahead does not take the place of who is seen through our window, as it does of whom only the lamp tells", () => {
  for (const [window, forward, taken] of [[true, 6.5, false], [true, 4, true], [false, 6.5, true]]) {
    const tracks = new Tracks(), lines = { width: 3.4, lanes: 0, lat: 0, cos: 1, at: (value) => value, slopeAt: () => 0 }, one = [{ key: "b", side: 1, forward: -4, lamp: !window, window }];
    for (let i = 0; i < 60; i++) tracks.behind(one, { v: 15 }, i / 60, i ? 1 / 60 : 0, lines);
    tracks.adopt({ key: "k", kind: "car", left: [0, 0] }, { cos: 1, sin: 0 }, 1, one, lines, [forward, 3.4]);
    assert.equal(tracks.beside.get("b").taken, taken, `${window} ${forward}`);
  }
});

test("each service counts only while it comes itself: with nothing but the model left we stand, unwarned and not driven", () => {
  const all = ["carState", "carControl", "selfdriveState"], seen = {};
  const run = (silent) => { let last = null; drive(8, { v: 12, car: () => ({ leftBlindspot: true, cruiseState: { enabled: true } }), told: () => null, silent: (t) => (t > 2 ? silent : []), each: (view, t, { clock }, input) => {
    if (at(t, 1.9)) assert.deepEqual([input.bsm[0], input.latActive, input.longActive, Math.round(clock.v)], [true, true, true, 12]);
    last = { bsm: input.bsm[0], lat: input.latActive, long: input.longActive, kph: Math.round(input.speedKph), way: Math.round(view.pathOpacity * 10) / 10, v: Math.round(clock.v * 100) / 100, travel: view.travel };
  } }); return last; };
  const { travel, ...left } = run(all);
  assert.deepEqual(left, { bsm: false, lat: false, long: false, kph: 43, way: 0, v: 0 }, "(how fast we were last stays to be read)"); assert.ok(travel > 24 + 12 && travel < 24 + 12 * 2.7, `${travel} m`);
  for (const one of all) { const { travel: _, ...rest } = run([one]); seen[one] = rest; }
  assert.deepEqual(seen, { carState: { bsm: false, lat: true, long: true, kph: 43, way: 1, v: 0 }, carControl: { bsm: true, lat: false, long: true, kph: 43, way: 1, v: 12 }, selfdriveState: { bsm: true, lat: true, long: true, kph: 43, way: 1, v: 12 } });
});

const LEAD = (dRel, over = {}) => ({ leadOne: { status: true, dRel, vRel: 0, vLead: 10, yRel: 0, radar: true, ...over } });
test("the car ahead goes when radarState falls silent, and a gap that is bridged is nothing newly seen", () => {
  const leads = [];
  drive(10, { v: 10, told: () => null, also: (st, now, t) => { if (t < 3) st.onRadar(LEAD(30), now); else if (t >= 7.95) st.onRadar({ leadOne: { status: false } }, now); }, each: ({ lead, cars }, t) => leads.push([t, lead, cars.length]) });
  assert.ok(leads.filter(([t]) => t > 1 && t < 3).every(([, lead]) => lead && near(lead.forward, 30, 0.5)));
  assert.ok(leads.filter(([t]) => t > 5.2).every(([, lead, cars]) => !lead && !cars), "nobody has told of it for seconds");
  // lost for half a second while we come nearer by 4 m a second: no step, and as fast as before
  let was = null, worst = 0;
  drive(6, { v: 14, told: () => null, also: (st, now, t) => st.onRadar(t > 3 && t < 3.5 ? { leadOne: { status: false } } : LEAD(50 - 4 * t, { vRel: -4 }), now), each: ({ lead }, t) => {
    if (t < 1.5) return;
    assert.ok(lead, `${t}`); if (was !== null) worst = Math.max(worst, Math.abs((was - lead.forward) * FPS - 4)); was = lead.forward;
  } });
  assert.ok(worst < 0.8, `${worst} m/s off`);
});

test("what only the radar sees goes on as a car only while it says so itself", () => {
  const run = (say) => { const seen = []; let next = 0; drive(5, { v: 0, told: () => null, each: ({ cars }, t, { tracks, clock }) => {
    while (next * 0.1 <= t) { const i = next++; tracks.radar([{ id: 7, x: 20, y: 0, rate: 0, kind: "car", ...say(i) }], 50 + t, clock, 50 + t); } seen.push([t, cars.length]); } }); return seen; };
  const first = run((i) => (i ? { sure: false, dyn: 1 } : { sure: true, dyn: 2 })), good = run(() => ({ sure: true, dyn: 3 }));
  assert.ok(first.filter(([t]) => t > 2).every(([, n]) => !n), "one good word, then none");
  assert.ok(good.filter(([t]) => t > 0.5).every(([, n]) => n === 1));
});

test("without any radarState the model's own first car is the one ahead", () => {
  const leads = [];
  drive(3, { v: 10, told: () => null, model: () => ({ leadsV3: [{ x: [30], y: [0], v: [10], prob: 0.98 }] }), each: ({ lead }, t) => { if (t > 1) leads.push(lead); } });
  assert.ok(leads.length > 100 && leads.every((lead) => lead && !lead.radar && near(lead.forward, 28.5, 1)), JSON.stringify(leads[0]));
});

test("what a message told of a line holds for the road it saw; from there on the stock camera's word does", () => {
  const YELLOW = LINES.map((l) => (l.place === 0 ? { ...l, style: "doubleSolid", color: "yellow" } : l)), look = (view) => { const o = view.road?.lines?.tracks.find((k) => k.place === 0), now = o?.looks.at(-1); return now ? `${now.color} ${now.style}` : ""; };
  const run = (types, told, seconds = 12) => { const seen = []; drive(seconds, { v: 15, types, told, each: (view, t) => seen.push([t, look(view)]) }); return (t) => seen.find(([s]) => s >= t)[1]; };
  const then = run(() => [2, 2, 2, 2], (t) => (t < 2 ? { lines: YELLOW } : null));
  assert.deepEqual([1.5, 4, 7.5, 11.5].map(then), ["yellow doubleSolid", "yellow doubleSolid", "white dashed", "white dashed"]);
  assert.equal(run(() => [0, 0, 0, 0], (t) => (t < 2 ? { lines: YELLOW } : null))(11.5), "white dashed", "the camera does not know either");
  // where there never was a Jetson the camera's word is the only one
  const alone = run((t) => (t < 3 ? [2, 2, 2, 2] : t < 6 ? [2, 1, 2, 2] : [2, 0, 2, 2]), () => null, 8);
  assert.deepEqual([2.5, 5, 7.5].map(alone), ["white dashed", "white solid", "white solid"]);
});

test("in reverse the road goes away from us also where the wheels do not tell which way they turn", () => {
  const run = (v, speed, gearShifter = "reverse") => { let last = null; const line4 = (t) => ({ id: 1, kind: "stopLine", color: "white", alpha: 1, xy: [10, -1.7, 10.4, -1.7, 10.4, 1.7, 10, 1.7].map((c, i) => (i % 2 ? c : c + 2 * t)) });
    drive(4, { v: 2, car: () => ({ vEgo: v, vEgoCluster: 2, gearShifter }), told: (t) => (speed === null ? null : { speed, marks: [line4(t)] }), each: (view, t, { clock }) => { last = { s: clock.s, stop: view.road?.marks?.[0]?.x0 }; } }); return last; };
  const told = run(2, -2); assert.ok(near(told.s, -8, 0.4) && near(told.stop, 18, 0.4), JSON.stringify(told));
  assert.ok(near(run(2, null).s, -8, 0.4), "only the gear says so");
  const own = run(-2, -2); assert.ok(near(own.s, -8, 0.4) && near(own.stop, 18, 0.4), "wheels that do tell");
  assert.ok(near(run(2, 2, "drive").s, 8, 0.4)); assert.ok(near(run(2, 2).s, 8, 0.4), "rolling forward with the lever in R");
});

test("one message that comes seconds late changes nothing; a comma that began anew is followed", () => {
  const run = (stamp) => { const seen = []; drive(5, { v: 10, told: (t) => ({ timestampEof: (t + 50 - 0.2) * 1e9, madeAt: (t + 50) * 1e9, marks: [{ id: 1, kind: "stopLine", color: "white", alpha: 1, xy: [0, -1.7, 0.4, -1.7, 0.4, 1.7, 0, 1.7].map((c, i) => (i % 2 ? c : c + 60 - 10 * t)) }], ...stamp(t) }), each: (view, t) => { if (t > 1) seen.push(view.road?.marks?.[0]?.x0 ?? null); } }); return seen; };
  const even = run(() => ({})), late = run((t) => (at(t, 3) ? { timestampEof: (t + 50 - 5.2) * 1e9, madeAt: (t + 50 - 5) * 1e9 } : {}));
  assert.ok(even.every((x, i) => x !== null && near(x, late[i], 0.05)), "it does not move by a metre");
  const time = new CommaTime();
  time.hear(100, 100.1); time.hear(96, 101); assert.ok(near(time.ours(101, 999), 101.1, 0.01), "it only came late");
  for (const [mono, now] of [[5, 102], [5.1, 102.1], [5.2, 102.2]]) time.hear(mono, now);
  assert.ok(near(time.ours(5.2, 999), 102.2, 0.01), "a comma that began anew");
  // the very first one an old one
  let last = null;
  drive(3, { v: 10, told: (t) => ({ timestampEof: (t + 50 - (t < 0.05 ? 5.2 : 0.2)) * 1e9, madeAt: (t + 50 - (t < 0.05 ? 5 : 0)) * 1e9 }), each: (_, t, { clock, time: own }) => { last = [clock.scale, own.ours(50 + t, 999) - 50 - t]; } });
  assert.ok(near(last[0], 1, 0.02) && Math.abs(last[1]) < 0.05, `${last}`);
});

test("pretty mode goes on showing the speed we had last when the car says no more, on a road that stands still", () => {
  const seen = [];
  both(6, { v: 12, car: () => ({ aEgo: 0.5 }), told: () => null, silent: (t) => (t > 1 ? ["carState"] : []), each: (pretty, _, t) => seen.push([t, pretty.travel, pretty.accel]) });
  const [, far] = seen.at(-1), [, was] = seen.find(([t]) => t >= 3); assert.equal(far, was, "it stands"); assert.ok(far > 12 * 2.4 && far < 12 * 2.6, `${far} m`);
  const st = new LiveState(); st.onModel({ laneLines: [line(0), line(0), line(0), line(0)], position: line(0) }, 53); st.onCarState({ vEgo: 12, aEgo: 0.5 }, 50);
  const { speedKph, rollKph, accel, road } = prettyInput(st, 53, [2, 2, 2, 2]); assert.deepEqual([Math.round(speedKph * 10) / 10, rollKph, accel, road.speed], [43.2, 0, 0.5, 0]);
});

test("one picture of the model, however often it is sent, is one look at the car ahead", () => {
  const leads = [], st = new LiveState(), model = { laneLines: [line(0), line(0), line(0), line(0)], position: line(0) };
  drive(7.5, { v: 0, told: () => null, model: () => ({ timestampEof: 49.9e9, leadsV3: [{ x: [30], y: [0], v: [0], prob: 0.98 }] }), each: ({ lead, cars, road }, t) => { leads.push(!!lead || cars.length > 0); if (t > 1) assert.ok(road.lines.show > 0, "the road stays"); } });
  assert.ok(leads.every((one) => !one));
  assert.deepEqual([10, 10, 9.95, 10.05, 10, 10.1, 3, 3.05, 0, 0].map((eof, i) => { st.onModel({ ...model, timestampEof: eof * 1e9 }, 50 + i); return st.told.md.n; }), [1, 1, 1, 2, 2, 3, 3, 4, 5, 6]);      // (3: started again, which counts when nothing newer has come for a while)
  assert.equal(st.rx.model, 59, "but the screen stays on");
});

test("the model's car ahead is as old as the picture it was seen in, however often the radar says that it has none", () => {
  const run = (eof) => { const seen = [];
    drive(6, { v: 0, told: () => null, model: (t) => ({ timestampEof: (49.9 + eof(t)) * 1e9, leadsV3: [{ x: [31.52], y: [0], v: [0], prob: 0.98 }] }), also: (st, now, t) => { if (Math.round(t * 20) % 2 === 0) st.onRadar({ leadOne: { status: false } }, now); },
      each: ({ cars }, t) => seen.push([t, cars.length ? cars[0].opacity : 0, cars[0]?.forward]) });
    return seen; };
  assert.ok(run(() => 0).every(([, alpha]) => alpha === 0), "one picture over and over");
  const on = run((t) => t), steady = on.filter(([t]) => t > 1), stopped = run((t) => Math.min(t, 3));
  assert.ok(steady.every(([, alpha, x]) => alpha === 1 && Math.abs(x - steady[0][2]) < 0.05), JSON.stringify(steady.find(([, alpha]) => alpha < 1)));
  assert.ok(stopped.every(([t, alpha]) => (t < 1 || (t < 3.2 ? alpha === 1 : t < 4.2 || alpha === 0))), "the pictures stop at 3 s");
});

test("a picture that is not drawn does not tell which way we go either", () => {
  for (const [eof, made] of [[45.8, 46], [50.8, 49]]) {
    let least = 9, drawn = 0;
    drive(3, { v: 2, stamped: true, told: (t) => (at(t, 1) ? { timestampEof: eof * 1e9, madeAt: made * 1e9, speed: -2, marks: [{ id: 1, kind: "stopLine", color: "white", alpha: 1, xy: [20, -1.7, 20.4, -1.7, 20.4, 1.7, 20, 1.7] }] } : null),
      each: ({ road }, t, { clock }) => { if (t > 0.5) least = Math.min(least, clock.v); drawn += road?.marks.length || 0; } });
    assert.deepEqual([Math.round(least * 10) / 10, drawn], [2, 0], `taken at ${eof}, sent at ${made}`);
  }
});

test("carState lost for seconds and back again: the road goes on from where it stood, no faster than we are", () => {
  let most = 0, was = null, last = null; const slow = [];
  drive(9, { v: 15, told: () => null, silent: (t) => (t > 1 && t < 5 ? ["carState"] : []), each: ({ travel, speed }, t, { clock }) => {
    if (was !== null && t > 1) most = Math.max(most, (travel - was) * FPS, speed); was = travel; last = speed; if (t > 4 && t < 5) slow.push(speed); assert.ok(picture({ road: null, cars: [], path: [], travel, speed }).every(Number.isFinite) && clock.t > 0);
  } });
  assert.ok(slow.every((v) => near(v, 0, 0.01)) && near(last, 15, 0.01)); assert.ok(most < 17.5, `${most} m/s`);
  // a turn that was lost meanwhile is not made up for either
  const clock = new EgoClock(); let turned = 0;
  for (let i = 0; i <= 480; i++) { const t = 50 + i / FPS; if (i % 6 === 0) { clock.hearSpeed(t, 15, 0); if (i <= 60 || i >= 360) clock.hearTurn(t, 0.3); } clock.advance(t); turned = Math.max(turned, clock.w); }
  assert.ok(turned < 0.36, `${turned} rad/s`);
});

test("a plan of our turn that is thrown away leaves the last good one, but only for its time", () => {
  let last = null;
  drive(7.5, { v: 15, told: () => null, car: () => ({ steeringAngleDeg: 0 }), model: (t) => ({ orientationRate: t < 1 ? { t: [0, 0.5, 1], z: [-0.3, -0.3, -0.3] } : { t: [0, 0.2, 0.6, 0.6], z: [0, 0, 0, 0] } }), each: (_, t, { clock }) => { last = [clock.w, clock.h]; } });
  assert.ok(near(last[0], 0, 0.001) && last[1] > 0.29 && last[1] < 0.3 * (1 + 0.6 + 0.5 + 0.1), `${last}`);
});

const STOP = [{ id: 1, kind: "stopLine", color: "white", alpha: 1, xy: [25, -1.7, 25.4, -1.7, 25.4, 1.7, 25, 1.7] }], line25 = ({ road }) => Math.round((road?.marks.find((m) => m.kind === "stopLine")?.alpha ?? 0) * 100) / 100;
test("one picture from the future holds up none of those that come after it", () => {
  const seen = [];
  both(3, { v: 0, stamped: true, told: (t) => ({ marks: STOP, timestampEof: (50 + t + (at(t, 1) ? 1.05 : -0.1)) * 1e9, madeAt: (50 + t) * 1e9 }), each: (pretty, ffsd, t) => { if (t > 0.9) seen.push([line25(pretty), line25(ffsd)]); } });
  assert.ok(seen.length > 100 && seen.every(([a, b]) => a === 1 && b === 1), JSON.stringify(seen.find(([a, b]) => a < 1 || b < 1)));
});

test("a message with something that is no number in any of its lists counts for nothing: the one that puts it right is taken", () => {
  const side = { id: 1, alpha: 1, near: [10, 3, 10, 9], far: [18, 3, 18, 9], inner: [] }, post = { id: 1, x: 20, y: 2, height: 0.8, alpha: 1, striped: false }, st = new LiveState();
  for (const bad of [{ open: [NaN, 35] }, { leftOpen: [NaN, 3] }, { rightOpen: [1, Infinity] }, { roadEnd: NaN }, { marks: [{ ...STOP[0], xy: [5, 0, NaN, 1, 6, 1] }] }, { sides: [{ ...side, far: [18, 3, 18, NaN] }] }, { sides: [{ ...side, inner: [NaN] }] },
    ...["x", "y", "height", "alpha"].map((name) => ({ posts: [post, { ...post, id: 2, [name]: NaN }] })), { marks: [STOP[0], { ...STOP[0], id: 2, alpha: NaN }] }, { lines: [...LINES.slice(1), { ...LINES[0], alpha: NaN }] }, { sides: [{ ...side, alpha: -Infinity }] }]) {
    const seen = [], told = (t) => (t < 1.05 ? { marks: STOP, timestampEof: (50 + t) * 1e9, ...(at(t, 1) ? bad : {}) } : { timestampEof: 51e9 });      // the last picture again, without the line
    both(1.6, { v: 0, told, each: (pretty, ffsd, t) => { if (t > 1.55) seen.push(line25(pretty), line25(ffsd)); } });
    assert.ok(seen.length && seen.every((alpha) => alpha === 0), `${JSON.stringify(bad)}: ${seen}`);
  }
  st.onRoadMarks({ valid: true, timestampEof: 10e9, center: [], marks: STOP, sides: [side], posts: [post, { id: 2 }], lines: LINES, open: [3, 9], leftOpen: [], rightOpen: null, roadEnd: 0 }, 1); assert.equal(st.rx.roadMarks, 1);
});

test("a line ends as it was last told, also when that came while it was still changing", () => {
  const style = (name) => ({ lines: LINES.map((l) => ({ ...l, style: name })) }), looks = (o) => o.looks.at(-1).style, last = {};
  both(10, { v: 0, types: () => [1, 1, 1, 1], told: (t) => (t < 0.95 ? style("solid") : at(t, 1) ? style("dashed") : at(t, 1.1) ? style("solid") : null), each: (pretty, ffsd, t) => {
    for (const { road } of [pretty, ffsd]) for (const o of road?.lines?.tracks || []) assert.ok(o.looks.length <= 2);
    if (t > 1.05 && t < 1.08) last.between = ffsd.road.lines.tracks.map(looks);
    if (at(t, 1.5)) last.soon = [pretty, ffsd].map(({ road }) => [...new Set(road.lines.tracks.map(looks))]);
    if (t > 9.9) last.late = [...new Set(ffsd.road.lines.paints().map((o) => o.dashed))];
  } });
  assert.deepEqual(last, { between: Array(5).fill("dashed"), soon: [["solid"], ["solid"]], late: [false] });
});

test("a green light from before the red one is none", () => {
  const navi = (when, lamp) => ({ connected: true, publishMonoTimeNanos: (50 + when) * 1e9, trafficSignal: { visible: true, present: true, distanceM: 30, receivedMonoTimeNanos: (50 + when) * 1e9, [`${lamp}Valid`]: true, [`${lamp}On`]: true } });
  const run = (greens) => { const lit = [0, 0], red = [0, 0];
    both(5, { v: 0, told: () => null, also: (st, now, t) => { if (greens.some((g) => at(t, g))) st.onCarrotNavi(navi(t, "green"), now); if (t > 0.19 && t < 0.81) st.onLongitudinalPlan({ trafficState: 1, signalObservationColor: 1 }, now); },
      each: (...views) => { for (const i of [0, 1]) { lit[i] = Math.max(lit[i], views[i].road?.signal?.lit[2] ?? 0); red[i] = Math.max(red[i], views[i].road?.signal?.lit[0] ?? 0); } } });
    return [red, lit]; };
  assert.deepEqual(run([0]), [[1, 1], [0, 0]], "the navigation's green was there first");
  assert.deepEqual(run([0, 1]), [[1, 1], [1, 1]], "it said so again after the red");
});

test("a red light told of after the green one puts it out, and its seconds; one from before that is only still around does not", () => {
  // the camera sees red to 0.7 s and green at 0.8 (and on, or not); red(t): when the phone last told of its red one, sent again every 0.2 s
  const run = (red, on, slow = () => 0) => { const lit = [[], []];
    both(4, { v: 0, told: () => null, also: (st, now, t) => {
      if (t < 0.71) st.onLongitudinalPlan({ trafficState: 2, signalObservationColor: 1 }, now); else if (at(t, 0.8) || (on && t > 0.8)) st.onLongitudinalPlan({ trafficState: 2, signalObservationColor: 2 }, now);
      const got = red(t);
      if (got !== null && Math.round(t * 20) % 4 === 0) st.onCarrotNavi({ connected: true, publishMonoTimeNanos: (50 + t - slow(t)) * 1e9, trafficSignal: { visible: true, present: true, distanceM: 30, receivedMonoTimeNanos: (50 + got) * 1e9, redValid: true, redOn: true, redRemainSec: 30 } }, now); },
      each: (...views) => { for (const i of [0, 1]) { const o = views[i].road?.signal; lit[i].push([t0(o?.lit[0]), t0(o?.lit[2]), t0(o?.secondsShow)]); } } });
    return lit; }, t0 = (v) => v ?? 0;
  const before = 0.5, each = (lit, from, good) => { for (const seen of lit) assert.ok(seen.slice(Math.round(from * FPS)).every(good), JSON.stringify(seen.slice(Math.round(from * FPS)).find((o) => !good(o)))); };
  for (const on of [false, true]) {
    each(run((t) => (t < before ? null : t < 1 ? before : Math.floor(t)), on), 1.5, ([red, green, seconds]) => red === 1 && green === 0 && seconds === 1);      // told anew every second
    for (const slow of [() => 0, (t) => (t > 0.9 ? 0.4 : 0)]) for (const seen of run((t) => (t < before ? null : before), on, slow)) assert.ok(seen.slice(FPS * 1.4, FPS * 2).every(([red, green, seconds]) => red === 0 && green === 1 && seconds === 0), `still around: ${seen[FPS * 1.5]}`);
  }
});

test("which light was told of last goes by the comma's clock, however late either comes; where it is not known, by when they came", () => {
  // the camera sees red to 0.7 s, and green at 0.8, which comes at `green`; the comma gets the phone's red one at `got` and sends it on at 1.1
  const run = (green, got, timed) => { let lit = null;
    both(1.8, { v: 0, told: () => null, also: (st, now, t) => {
      if (t < 0.71 || at(t, green)) { const seen = t < 0.71 ? 1 : 2; st.onLongitudinalPlan({ trafficState: seen, signalObservationColor: seen }, now, timed ? 50 + (seen === 1 ? t : 0.8) : 0); }
      if (at(t, 1.1)) st.onCarrotNavi({ connected: true, publishMonoTimeNanos: (got < 0.9 ? got + 0.01 : 1.1) * 1e9 + 50e9, trafficSignal: { visible: true, present: true, distanceM: 30, receivedMonoTimeNanos: (50 + got) * 1e9, redValid: true, redOn: true } }, now); },
      each: (pretty, ffsd) => { lit = [pretty, ffsd].map(({ road }) => road?.signal?.lit.map((v) => Math.round(v))); } });
    return lit; }, RED = [[1, 0, 0], [1, 0, 0]], GREEN = [[0, 0, 1], [0, 0, 1]];
  assert.deepEqual(run(1.05, 1, true), RED, "the green one came late"); assert.deepEqual(run(0.8, 1, true), RED);
  assert.deepEqual(run(0.8, 0.75, true), GREEN, "the red one came late");
  assert.deepEqual([run(1.05, 1, false), run(0.8, 0.75, false)], [GREEN, RED], "no time of the plan's own");
});

/** The way of the camera, 1.7 m before the rear axle, round a corner of this radius. */
const corner = (radius, degrees, side = 1) => { const all = Array.from({ length: 33 }, (_, i) => degrees * Math.PI / 180 * (i / 32) ** 2); return { x: all.map((a) => radius * Math.sin(a) - 1.7 * (1 - Math.cos(a))), y: all.map((a) => side * (radius * (1 - Math.cos(a)) + 1.7 * Math.sin(a))) }; };
test("a way that turns off is taken however near ahead of us it ends; one that is short because we stop leaves the last one", () => {
  const run = (position, v = 2) => { let last = null; drive(5, { v, told: () => null, model: (t) => ({ timestampEof: (49.91 + t) * 1e9, position: position(t) }), each: (view) => { last = view; } }); return [3, 4, 5, 6].map((x) => lateralAt(last.path, x)).concat(last.pathOpacity); };
  for (const [radius, degrees] of [[6, 90], [9, 90], [6, 180], [15, 150], [6, 50]]) for (const side of [1, -1]) {
    const way = corner(radius, degrees, side), seen = run((t) => (t < 1 ? line(0) : way)), alone = run(() => way);
    assert.ok(seen.every((v, i) => near(v, alone[i], 0.05)) && seen[1] * side > 1 && seen[4] === 1, `${radius} m, ${degrees * side}: ${seen} for ${alone}`);
  }
  const stop = { x: [0, 1, 2.5, 4, 5.57], y: [0, 0, -0.2, -0.9, -1.9] };
  assert.ok(run((t) => (t < 1 ? line(0) : stop)).slice(0, 4).every((y) => near(y, 0, 0.01)), "standing, the model's way may point anywhere");
  // only its last bit points far aside, while we stand
  for (const more of [[0.6], [0.4, 0.4]]) {
    const last = { x: [0], y: [0] };
    for (const [a, long] of [[0, 0.6], [0, 0.6], [0, 0.6], [0.16, 0.6], [0.35, 0.6], [0.54, 0.6], ...more.map((m) => [0.72, m])]) for (let i = 0; i < 4; i++) {
      last.x.push(last.x.at(-1) + long / 4 * Math.cos(a)); last.y.push(last.y.at(-1) + long / 4 * Math.sin(a));
    }
    while (last.x.length < 33) { last.x.push(last.x.at(-1)); last.y.push(last.y.at(-1)); }
    assert.ok(run((t) => (t < 1 ? line(0) : last), 0).slice(0, 4).every((y) => near(y, 0, 0.01)), "nor is that a turn");
  }
  // but a short bend that we drive is one
  const bend = corner(10.5, 40);
  assert.ok(run((t) => (t < 1 ? line(0) : bend))[3] > 1);
});

test("a way that comes back towards us ends where it is the furthest ahead, on both screens", () => {
  const way = corner(15, 150), reach = Math.max(...way.x), aside = way.y[way.x.indexOf(reach)]; let views = null;
  assert.ok(reach > 13 && way.x.at(-1) < 5);
  both(5, { v: 2, told: () => null, model: (t) => ({ timestampEof: (49.91 + t) * 1e9, position: way }), each: (...now) => { views = now; } });
  assert.ok(near(views[0].pathEnd, reach, 0.1) && views[1].pathEnd > 11 && views[1].pathEnd < reach, `${views.map((v) => v.pathEnd)} of ${reach}`);
  assert.ok(Math.abs(lateralAt(views[0].path, reach)) < aside + 0.5, "it does not sweep aside to where the way ends");
  // the road is where we go when the model sees no line: as far as the way leads ahead
  let road = null; const wide = corner(20, 135);
  assert.ok(wide.x.at(-1) < 15); drive(3, { v: 0, told: () => null, model: (t) => ({ timestampEof: (49.91 + t) * 1e9, position: wide, laneLineProbs: [0, 0, 0, 0], roadEdges: [] }), each: (view) => { road = view.road; } });
  assert.ok(road?.lines?.show === 1 && near(road.lines.at(road.lines.lat, 10), lateralAt(wide.x.map((x, i) => [x, wide.y[i]]), 10), 0.3), `${road?.lines?.show}`);
});

test("a radar that says there is no car ahead is believed, whatever else it says of it", () => {
  const st = new LiveState(); st.onRadar(LEAD(30), 1); assert.equal(st.rs.st, true);
  st.onRadar({ leadOne: { status: false, dRel: 1001 } }, 1.1); assert.deepEqual([st.rs.st, st.told.rs.at], [false, 1.1]);
  st.onRadar(LEAD(1001), 1.2); assert.equal(st.told.rs.at, 1.1, "a car a kilometre away is none");
  st.onRadar({ leadOne: undefined }, 1.3); assert.equal(!!st.rs.st, false);
});

test("a message that says it knows nothing does not tell how fast the road goes by", () => {
  let last = null;
  drive(8, { v: 15, told: () => ({ valid: false, speed: 0 }), each: (view, _, { clock }) => { last = [clock.scale, view.speed]; } });
  assert.deepEqual(last.map((v) => Math.round(v * 100) / 100), [1, 15]);
});

test("the steering wheel is kept for a moment only, also where nothing tells of a turn", () => {
  const clock = new EgoClock();
  for (let i = 0; i < 2000; i++) clock.hearWheel(i * 0.05, i % 7);
  assert.ok(clock.wheel.length <= 30, `${clock.wheel.length}`);
});

// ---------- our own way at the end of our road ----------
/** Where the band of our way is cut, and how many metres of it are left within 40 m. */
const cutOf = (view) => (view.pathStop === undefined ? view.road?.lines?.end : view.pathStop) || null;
const wayLeft = (view) => { const cut = cutOf(view); let sum = 0; for (let x = 2; x < Math.min(40, view.pathEnd); x += 0.25) { const u = cut ? Math.min(1, Math.max(0, (x - cut.x) / 6 + 1)) : 0; sum += 0.25 * view.pathOpacity * (1 - (cut?.w || 0) * u * u * (3 - 2 * u)); } return sum; };
test("our own way stays whole while we turn off into the road that crosses ours, also when our road is lost meanwhile", () => {
  // our road ends 30 m ahead, at the far kerb of one 12 m wide whose middle we turn into, 7 m round
  const V = 5, END = 30, R = 7, FROM = END - 6 - R, seen = [];
  for (const side of [1, -1]) {
    const place = (s) => { const a = Math.min(Math.PI / 2, Math.max(0, (s - FROM) / R)), on = Math.max(0, s - FROM - R * Math.PI / 2); return { x: Math.min(s, FROM) + R * Math.sin(a), y: side * (R * (1 - Math.cos(a)) + on), h: a * side }; };
    const from = ({ x, y, h }, X, Y) => { const dx = X - x, dy = Y - y; return [dx * Math.cos(h) + dy * Math.sin(h), dy * Math.cos(h) - dx * Math.sin(h)]; };      // h: to the right
    const rate = (s) => (s > FROM && s < FROM + R * Math.PI / 2 ? side * V / R : 0);
    let last = null, least = Infinity, step = 0, turned = 0;
    drive(9, { v: V, told: (t) => {
      const p = place(V * t); if (Math.abs(p.h) > 1) return { center: [], yawRate: -rate(V * t), roadEnd: 0 };
      const center = [-25, -15, 0, 15, 30].map((far) => from(p, p.x + far, 0)); return { center: center.flat(), yawRate: -rate(V * t), roadEnd: from(p, END, 0)[0] };
    }, model: (t) => {
      const p = place(V * t), way = XS.map((x) => { const q = place(V * t + x / 2.5); return from(p, q.x, q.y); }), times = [0, 0.25, 0.5, 1, 1.5, 2];
      return { timestampEof: (49.91 + t) * 1e9, position: { x: way.map((q) => q[0]), y: way.map((q) => q[1]) }, laneLineProbs: [0, 0, 0, 0], roadEdges: [], orientationRate: { t: times, z: times.map((k) => rate(V * (t + k))) } };
    }, each: (view, t, { clock }) => {
      if (t < 1) return; const now = wayLeft(view);
      if (last !== null) step = Math.max(step, Math.abs(now - last)); last = now; least = Math.min(least, now - Math.min(40, view.pathEnd)); turned = clock.h;
    } });
    assert.ok(Math.abs(Math.abs(turned) - Math.PI / 2) < 0.1, `we turned ${turned}`); seen.push([least, step]);
  }
  for (const [least, step] of seen) assert.ok(least > -4 && step < 1.5, `${-least.toFixed(1)} m of it were missing, ${step.toFixed(1)} m came or went from one picture to the next`);
});

test("a way that goes straight on ends with our road; one that turns off instead is cut no more, over 0.3 s", () => {
  const V = 10, out = []; let miss = 0;
  drive(5, { v: V, told: (t) => { const end = 45 - V * t; return { roadEnd: Math.abs(end) < 0.01 ? 0.01 : end, open: [end, 1000], leftOpen: [end, 1000], rightOpen: [end, 1000] }; }, each: (view, t) => {
    const cut = cutOf(view), end = view.road?.lines?.end; if (t < 1) return;
    if (t < 4) { miss = Math.max(miss, Math.abs(cut.x - (45 - V * t))); assert.ok(near(cut.w, 1, 1e-3), `whole at ${t}`); } else if (end) assert.ok(Math.abs((cut?.w || 0) - end.w) < 0.15);
    out.push(cut?.w || 0);
  } });
  assert.ok(miss < 0.4 && out.at(-1) === 0, `${miss} m from the end`);
  const way = corner(9, 90), w = [];
  drive(5, { v: 3, told: (t) => ({ roadEnd: 30 - 3 * t }), model: (t) => ({ timestampEof: (49.91 + t) * 1e9, position: t < 2 ? line(0) : way }), each: (view, t) => { if (t > 1) w.push(cutOf(view)?.w || 0); } });
  const going = w.filter((v) => v > 0.001 && v < 0.999).length / FPS;
  assert.ok(near(w[0], 1, 1e-3) && w.at(-1) === 0, `${w[0]} to ${w.at(-1)}`); assert.ok(going > 0.25 && going < 0.6, `${going} s`);
  assert.ok(w.every((v, i) => !i || Math.abs(v - w[i - 1]) < 0.06), "never in one go");
});

// ---------- into the next lane, by the model alone ----------
const W = 3.4, glide = (t, from, long) => { const u = Math.max(0, Math.min(1, (t - from) / long)); return u * u * u * (u * (6 * u - 15) + 10); };
/** As the model tells of it on logs: from when we leave the middle until we are nearly in the next one's it is not sure of any line; it has the
 * lines right until we are over one, and then those of the next lane, nearer to where they are for a car in the middle. at(t): how far to the
 * right of our first lane's middle we are. */
const changing = (at, side, from, to) => (now) => {
  const t = now - 0.09, way = (u) => (at(u + 0.01) - at(u - 0.01)) / 0.02 / 15, y = at(t), h = way(t), own = Math.round(y / W), off = y - own * W, unsure = Math.abs(y) > 0.45 && Math.abs(y - side * W) > 0.45;      // (its picture is 0.09 s old when it comes)
  const lines = [-1.5, -0.5, 0.5, 1.5].map((k) => line((x) => k * W - (own ? off * 0.5 : off) - h * x)), times = [0, 0.1, 0.2, 0.4, 0.7, 1];
  return { laneLines: lines, laneLineProbs: unsure ? [0.05, 0.08, 0.08, 0.05] : [0.9, 0.9, 0.9, 0.9], roadEdges: [line((x) => -8 - y - h * x), line((x) => 8 - y - h * x)], roadEdgeStds: [0.3, 0.3],
    position: line((x) => at(t + x / 15) - y - h * x), orientationRate: { t: times, z: times.map((u) => (way(t + u + 0.05) - way(t + u - 0.05)) / 0.1) },
    meta: now >= from && now < to ? { laneChangeState: now < to - 1 ? 2 : 3, laneChangeDirection: side < 0 ? 1 : 2 } : { laneChangeState: 0, laneChangeDirection: 0 } };
};
/** The line that we go over (or towards), followed from frame to frame: where it is at the end, for how long it was not there, how far it went back, how fast it went. */
function followed(side) {
  const o = { y: null, lost: 0, back: 0, fast: 0, far: 0 };
  o.see = (lines) => {
    const seen = lines.filter((l) => l.alpha > 0.85);
    if (o.y === null) { o.y = seen.map((l) => l.at).filter((y) => y * side > 0).sort((a, b) => Math.abs(a) - Math.abs(b))[0]; o.top = o.y * side; return; }
    const next = seen.sort((a, b) => Math.abs(a.at - o.y) - Math.abs(b.at - o.y))[0];
    if (!next || Math.abs(next.at - o.y) > 0.5) { o.lost++; return; }
    o.fast = Math.max(o.fast, Math.abs(next.at - o.y) * FPS); o.y = next.at; o.top = Math.min(o.top, o.y * side); o.back = Math.max(o.back, o.y * side - o.top);
  };
  return o;
}
const linesOf = { ffsd: (view) => (view.road?.lines ? view.road.lines.tracks.map((o) => ({ at: view.road.lines.lateral(o.place, 1), alpha: o.alpha * view.road.lines.show * view.road.lines.strength(1) })) : []), pretty: (view) => view.lanes.map((l) => ({ at: lateralAt(l.points, 1), alpha: l.opacity })) };

for (const side of [-1, 1]) test(`into the next lane to the ${side < 0 ? "left" : "right"} by the model alone: the road goes over to the other side by one lane, evenly, and the line we go over is always there`, () => {
  const at = (t) => side * W * glide(t, 3, 5), seen = { pretty: followed(side), ffsd: followed(side) }, own = {};
  both(12, { told: () => null, model: changing(at, side, 2.5, 8), car: (t) => ({ [side < 0 ? "leftBlinker" : "rightBlinker"]: t > 2 && t < 7 }), each: (pretty, ffsd, t) => {
    if (t < 2) return;
    seen.pretty.see(linesOf.pretty(pretty)); seen.ffsd.see(linesOf.ffsd(ffsd));
    if (t > 5.8 && t < 11) for (const [name, view] of [["pretty", pretty], ["ffsd", ffsd]]) { const y = linesOf[name](view).filter((l) => l.alpha > 0.85).map((l) => l.at); if (t > 7 && !(y.some((v) => v < 0 && v > -W) && y.some((v) => v > 0 && v < W))) own[name] = (own[name] || 0) + 1; }
  } });
  for (const name of ["ffsd", "pretty"]) {
    const o = seen[name];
    assert.equal(o.lost, 0, `${name}: gone for ${o.lost} frames`); assert.ok(o.back < 0.1, `${name}: ${o.back} m back`); assert.ok(o.fast < 2.2, `${name}: ${o.fast} m/s`);
    assert.ok(near(o.y, -side * W / 2, 0.25), `${name}: at ${o.y} in the end`); assert.equal(own[name] || 0, 0, `${name}: the lane we are in has its two lines`);
  }
});

test("a change of lanes that is given up goes back to where it was, and counts for none", () => {
  const at = (t) => W * 0.4 * (glide(t, 3, 2.5) - glide(t, 6, 2.5)), least = { pretty: 9, ffsd: 9 }, last = {}; let lost = 0, places = null;
  both(13, { told: () => null, model: changing(at, 1, 2.5, 6.5), car: (t) => ({ rightBlinker: t > 2 && t < 6 }), each: (pretty, ffsd, t) => {
    if (t < 2) return;
    for (const [name, view] of [["pretty", pretty], ["ffsd", ffsd]]) { const y = linesOf[name](view).filter((l) => l.alpha > 0.85 && l.at > -0.4).map((l) => l.at).sort((a, b) => a - b)[0]; if (y === undefined) lost++; else { least[name] = Math.min(least[name], y); last[name] = y; } }
    places = ffsd.road.lines.tracks.map((o) => o.place);
  } });
  assert.equal(lost, 0);
  for (const name of ["ffsd", "pretty"]) assert.ok(near(least[name], W / 2 - W * 0.4, 0.3) && near(last[name], W / 2, 0.1), `${name}: ${least[name]}, then ${last[name]}`);
  assert.deepEqual(places, [-1, 0, 1, 2]);
});

/** Straight, and from 3 s on round a bend (R: m, to the right); side: into the next lane from 4 s on, in 4 s. at: where a line k lanes to the right of our first lane's middle is x m ahead. */
const bent = (R, V, side = 0) => {
  const off = (t) => side * W * glide(t, 4, 4), pose = (t) => { const s = V * (t - 3), h = Math.max(0, s) / R, lean = (off(t + 0.02) - off(t - 0.02)) / 0.04 / V; return { x: Math.min(s, 0) + R * Math.sin(h) - Math.sin(h) * off(t), y: R * (1 - Math.cos(h)) + Math.cos(h) * off(t), h: h + lean }; };
  const at = (t, k, x) => {      // along the line until it is x ahead
    const p = pose(t), c = Math.cos(p.h), n = Math.sin(p.h), see = (s) => { const h = Math.max(0, s) / R, dx = Math.min(s, 0) + (R - k * W) * Math.sin(h) - p.x, dy = R - (R - k * W) * Math.cos(h) - p.y; return [dx * c + dy * n, dy * c - dx * n]; };
    let a = V * (t - 3) - 5, b = a + Math.min(260, Math.abs(R) * 1.3 + 5); for (let i = 0; i < 40; i++) { const m = (a + b) / 2; if (see(m)[0] < x) a = m; else b = m; } return see(a)[1];
  };
  const model = (now) => {
    const t = now - 0.09, own = Math.round(off(t) / W), sure = Math.abs(off(t) - own * W) < 0.45, times = [0, 0.1, 0.2, 0.4, 0.7, 1];
    return { laneLines: [-1.5, -0.5, 0.5, 1.5].map((k) => line((x) => at(t, own + k, x))), laneLineProbs: sure ? [0.05, 0.9, 0.9, 0.05] : [0.05, 0.08, 0.08, 0.05], roadEdges: [line((x) => at(t, -2, x)), line((x) => at(t, 2, x))], roadEdgeStds: [0.3, 0.3],
      position: line((x) => at(t, own, x)), orientationRate: { t: times, z: times.map((u) => (pose(t + u + 0.03).h - pose(t + u - 0.03).h) / 0.06) },
      meta: side && now >= 3.8 && now < 8 ? { laneChangeState: 2, laneChangeDirection: side < 0 ? 1 : 2 } : { laneChangeState: 0, laneChangeDirection: 0 } };
  };
  return { at, model, off };
};
for (const [R, V] of [[400, 25], [-400, 25], [80, 10], [-80, 10]]) for (const signal of [-1, 1]) test(`with the signal to the ${signal < 0 ? "left" : "right"} on round a bend (${R} m, ${V} m/s) we stay in our lane, and the kerbs stay`, () => {
  const road = bent(R, V); let worst = 0, rims = 9, other = 0;
  both(9, { v: V, told: () => null, model: road.model, car: (t) => ({ [signal < 0 ? "leftBlinker" : "rightBlinker"]: t > 1.5 }), each: (pretty, view, t) => {
    if (t < 1.5) return;
    const own = linesOf.pretty(pretty).filter((l) => l.alpha > 0.85); assert.equal(own.length, 2, `pretty mode, ${t.toFixed(2)} s`);
    for (const l of pretty.lanes) if (l.opacity > 0.85) other = Math.max(other, Math.min(...[-0.5, 0.5].map((k) => Math.abs(lateralAt(l.points, 20) - road.at(t, k, 20)))));
    const { lines } = view.road; assert.equal(lines.lanes, 0, `${t.toFixed(2)} s`);
    assert.equal(linesOf.ffsd(view).filter((l) => l.alpha > 0.85).length, 2, `${t.toFixed(2)} s`);
    worst = Math.max(worst, Math.abs(lines.lateral(0.5, 20) - road.at(t, 0, 20)));
    for (const rim of lines.rims) rims = Math.min(rims, rim.alpha ?? 1);
  } });
  assert.ok(worst < 0.6 && other < 1,      // (its smoother is as late without the signal)
    `${worst} m, ${other} m in pretty mode`); assert.ok(rims > 0.9, `kerbs at ${rims}`);
});
for (const [R, V] of [[400, 25], [-400, 25], [120, 14], [-120, 14]]) for (const side of [-1, 1]) test(`into the next lane to the ${side < 0 ? "left" : "right"} round a bend (${R} m, ${V} m/s): one lane, and the road bends as it does`, () => {
  const road = bent(R, V, side), lanes = new Set(); let worst = 0, end = null;
  drive(13, { v: V, told: () => null, model: road.model, car: (t) => ({ [side < 0 ? "leftBlinker" : "rightBlinker"]: t > 3 && t < 7 }), each: (view, t) => {
    if (t < 1.5) return;
    const { lines } = view.road; lanes.add(lines.lanes); if (Math.abs(t - 6) < 1.8) assert.equal(view.changing, true); else if (t > 8.2) assert.equal(view.changing, false);
    const y = lines.lateral(0.5, 20); worst = Math.max(worst, Math.min(...[0, side].map((k) => Math.abs(y - road.at(t, k, 20))))); if (t > 10) end = Math.abs(y - road.at(t, side, 20));
  } });
  assert.deepEqual([...lanes].sort(), [0, side].sort()); assert.ok(worst < 1.3 && end < 0.4, `${worst} m, ${end} m in the end`);
});

test("at walking pace, too, a change of lanes that is given up counts for none", () => {
  for (const V of [5, 6]) for (const side of [-1, 1]) {
    const off = (t) => side * W * 0.45 * Math.sin(Math.PI * Math.max(0, Math.min(1, (t - 3) / 4))) ** 2, way = (t) => (off(t + 0.02) - off(t - 0.02)) / 0.04 / V, times = [0, 0.1, 0.2, 0.4, 0.7, 1];
    drive(11, { v: V, told: () => null, car: (t) => ({ [side < 0 ? "leftBlinker" : "rightBlinker"]: t > 3 && t < 7 }), model: (now) => { const t = now - 0.09, y = off(t), h = way(t), on = t > 3 && t < 7;
      return { laneLines: [-1.5, -0.5, 0.5, 1.5].map((k) => line((x) => k * W - y - (on ? 0.4 : 1) * h * x)), laneLineProbs: Math.abs(y) < 0.3 * W ? [0.1, 0.9, 0.9, 0.1] : [0.05, 0.05, 0.05, 0.05], position: line(0),
        orientationRate: { t: times, z: times.map((u) => (way(t + u + 0.03) - way(t + u - 0.03)) / 0.06) }, meta: { laneChangeState: on ? 2 : 0, laneChangeDirection: side < 0 ? 1 : 2 } }; },
      each: (view, t) => { if (t > 2) assert.equal(view.road.lines.lanes, 0, `${V} m/s, ${t.toFixed(2)} s`); } });
  }
});

test("a road where no line was ever seen is not kept while we turn off: the model's lines count from when it sees them", () => {
  let first = null;
  drive(6, { v: 7, told: () => null, car: () => ({ rightBlinker: true }), model: (t) => ({ laneLineProbs: t < 3 ? [0, 0, 0, 0] : [0.9, 0.9, 0.9, 0.9], position: line((x) => 0.4 * x) }), each: (view, t) => { if (first === null && linesOf.ffsd(view).some((l) => l.alpha > 0.5)) first = t; } });
  assert.ok(first > 3 && first < 3.6, `there at ${first} s`);
});

const seen_ = (view, name) => linesOf[name](view).filter((l) => l.alpha > 0.5).map((l) => l.at).sort((a, b) => a - b);
const ASIDE = [-5.6, -2.2, 1.2, 4.6];      // the middle of our lane is 0.5 m to the left of us: the signal alone holds the road then
test("the road's end that the last roadMarks told does not cut our way when they stop, signal or not", () => {
  for (const on of [false, true]) {
    let cut = 0, before = 0;
    drive(8, { v: 8, car: (t) => ({ rightBlinker: on && t > 1.8 }), model: () => ({ laneLines: ASIDE.map(line), laneLineProbs: [0.05, 0.95, 0.95, 0.05] }),
      told: (t) => (t < 2 ? { center: [-10, -0.5, 0, -0.5, 50, -0.5, 100, -0.5], roadEnd: 65 - 8 * t, open: [30 - 8 * t, 40 - 8 * t] } : null),
      each: (view, t) => { if (t > 1.5 && t < 2 && view.road.lines.gaps.ends.length) before++; if (t > 4) { if (view.pathStop && view.pathStop.w > 0) cut++; assert.equal(view.road.lines.gaps.ends.length + view.road.lines.gaps.open.length, 0, `${on}, ${t.toFixed(2)} s`); } } });
    assert.ok(before > 10); assert.equal(cut, 0, `signal ${on}: ${cut} frames`);
  }
});

test("a line beyond the road's edge stays left out in pretty mode when the signal comes on", () => {
  let most = -9;
  both(6, { v: 12, told: () => null, car: (t) => ({ rightBlinker: t > 2 }), model: () => ({ laneLines: ASIDE.map(line), laneLineProbs: [0.05, 0.95, 0.95, 0.6], roadEdges: [line(-3), line(2)], roadEdgeStds: [0.1, 0.1] }),
    each: (pretty, _view, t) => { if (t > 1) most = Math.max(most, ...pretty.lanes.filter((l) => l.opacity > 0.05).map((l) => lateralAt(l.points, 10))); } });
  assert.ok(most < 2, `a line at ${most} m`);
});

test("a line beyond a road's edge that is seen only later, or one that ends near ahead, is left out in pretty mode, too", () => {
  const edges = (r) => [line(-3), line(r)], short = { x: [0, 2, 4, 6, 8], y: [4.6, 4.6, 4.6, 4.6, 4.6] };
  for (const [what, model] of [["seen later", (t) => ({ roadEdges: t < 2.2 ? [] : edges(2) })], ["nearer now", (t) => ({ roadEdges: edges(t < 2.2 ? 6 : 2) })], ["a short line", () => ({ roadEdges: edges(2), laneLines: [...ASIDE.slice(0, 3).map(line), short] })]]) {
    let line_ = -9, road = -9, held = 0;
    both(6, { v: 12, told: () => null, car: (t) => ({ rightBlinker: t > 1.8 }), model: (t) => ({ laneLines: ASIDE.map(line), laneLineProbs: [0.05, 0.95, 0.95, 0.6], roadEdgeStds: [0.1, 0.1], ...model(t) }),
      each: (pretty, _view, t) => { if (t < 3.7) return; held++; line_ = Math.max(line_, ...pretty.lanes.filter((l) => l.opacity > 0.05).map((l) => lateralAt(l.points, 10))); road = Math.max(road, lateralAt(pretty.rightEdge, 10)); } });
    assert.ok(held > 100 && line_ < 2 && road < 2.5, `${what}: a line at ${line_} m, the road to ${road} m`);
  }
});

test("the lines beside us go to the side without the outer one: that one is still left out where it lies beyond the road's edge", () => { for (const [lines, sure, edge, less = null] of [[[-5.6, -2.8, 0.6, 4.6], [0.05, 0.18, 0.18, 0.6], 3.9], [[-5.6, -2.8, 0.6, 4.6], [0.05, 0.18, 0.18, 0.6], 3.9, 0.2], [[-5.6, -2.2, 1.2, 3.6], [0.05, 0.95, 0.95, 0], 3.9], [[-5.6, -3.05, 0.35, 5.5], [0.05, 0.18, 0.18, 0.6], 3.75]]) {
  let line_ = -9, road = -9, held = 0;
  both(8, { v: 12, told: () => null, car: (t) => ({ rightBlinker: t > 2 }), model: (t) => ({ laneLines: (t < 2 ? [-5.6, -2.2, 1.2, 4.6] : lines).map(line), laneLineProbs: t < 2 ? [0.05, 0.95, 0.95, 0.6] : less !== null && t > 3 && t < 6 ? [...sure.slice(0, 3), less] : sure, roadEdges: t < 2 ? [] : [line(-5), line(edge)], roadEdgeStds: [0.1, 0.1] }),
    each: (pretty, _view, t) => { if (t < 5) return; held++; line_ = Math.max(line_, ...pretty.lanes.filter((l) => l.opacity > 0.05).map((l) => lateralAt(l.points, 10))); road = Math.max(road, lateralAt(pretty.rightEdge, 10)); } });
  assert.ok(held > 100 && line_ < 3.9 && road < 4.4, `${lines}: a line at ${line_} m, the road to ${road} m`);
} });

test("a line that comes back while the signal is on looks as it does now, not as it did when it went", () => {
  for (const [gone, from, before = 0] of [[0.2, 1.6], [1.1, 1.6], [0.2, 2.2], [0.2, 2.6], [0.2, 2.2, 2], [0.2, 2.45, 2]]) {      // (told of as solid before it comes back, just then, or later: unknown or still as before until then)
    const kinds = (t) => [2, 2, from > 2 && t > 1.5 && t < from ? before : t < from ? 2 : 1, 2]; let there = 0;
    both(7, { v: 15, told: () => null, types: kinds, car: (t) => ({ rightBlinker: t > 2 }), model: (t) => ({ laneLines: ASIDE.map(line), laneLineProbs: [0.05, 0.95, t > 1.5 && t < 1.9 + gone ? 0.05 : 0.95, 0.05] }),
      each: (pretty, view, t) => { if (t < 5) return; there++;
        assert.equal(view.road.lines.tracks.find((o) => o.on && o.place === 1).looks.at(-1).style, "solid", `gone for ${gone} s`);
        assert.equal(pretty.lanes.find((l) => l.opacity > 0.5 && lateralAt(l.points, 5) > 0).style, "solid", `in pretty mode, gone for ${gone} s`); } });
    assert.ok(there > 50);
  }
});

test("what a message told of a line that came back stays for as far as it saw it, whatever the car says of it", () => {
  let there = 0;
  drive(8, { v: 15, types: () => [2, 2, 2, 2], told: (t) => (t > 2.6 && t < 4.9 ? { lines: LINES.map((l) => (l.place === 1 ? { ...l, style: "solid" } : l)) } : null), car: (t) => ({ rightBlinker: t > 2 }), model: (t) => ({ laneLines: ASIDE.map(line), laneLineProbs: [0.05, 0.95, t > 1.5 && t < 2.1 ? 0.05 : 0.95, 0.05] }),
    each: (view, t) => { if (t < 5.2 || t > 7.5) return; there++; assert.equal(view.road.lines.tracks.find((o) => o.on && o.place === 1).looks.at(-1).style, "solid", `${t} s`); } });
  assert.ok(there > 50);
});

test("a line that came back becomes solid when the car says so late: after the road was let go for a moment, and past what a message saw", () => {
  let there = 0; const asked = (t) => (t < 2.45 ? 2 : 1);
  both(7, { v: 15, told: () => null, types: (t) => [2, 2, asked(t), 2], car: (t) => ({ rightBlinker: t > 2 }), model: (t) => ({ laneLines: ASIDE.map((y) => line(y + (t > 2.12 && t < 2.28 ? 0.1 : 0))), laneLineProbs: [0.05, 0.95, t > 1.5 && t < 2.1 ? 0.05 : 0.95, 0.05] }),
    each: (_pretty, view, t) => { if (t < 5) return; there++; assert.equal(view.road.lines.tracks.find((o) => o.on && o.place === 1).looks.at(-1).style, "solid", `${t} s`); } });
  drive(10, { v: 25, types: (t) => [2, 2, t < 7.5 ? 0 : 1, 2], told: (t) => (t > 2.6 && t < 4.9 ? { lines: LINES } : null), car: (t) => ({ rightBlinker: t > 2 }), model: (t) => ({ laneLines: ASIDE.map(line), laneLineProbs: [0.05, 0.95, t > 1.5 && t < 2.1 ? 0.05 : 0.95, 0.05] }),
    each: (view, t) => { if (t < 8.5) return; there++; assert.equal(view.road.lines.tracks.find((o) => o.on && o.place === 1).looks.at(-1).style, "solid", `past the message, ${t} s`); } });
  assert.ok(there > 100);
});

test("an outer line that was seen elsewhere for a moment only is left out as soon as it lies beyond the road's edge", () => {
  let most = 0;
  both(12, { v: 12, told: () => null, car: (t) => ({ rightBlinker: t > 2 }), model: (t) => ({ laneLines: [-5.6, -2.2, 1.2, t > 3 && t < 3.2 ? 4.0 : 4.6].map(line), laneLineProbs: [0.05, 0.95, 0.95, t < 3.2 ? 0.6 : 0], roadEdges: t < 6 ? [] : [line(-5), line(3.9)], roadEdgeStds: [0.1, 0.1] }),
    each: (pretty, _view, t) => { if (t > 9) most = Math.max(most, ...pretty.lanes.filter((l) => l.opacity > 0.05).map((l) => lateralAt(l.points, 10))); } });
  assert.ok(most > 0 && most < 3.9, `a line at ${most} m`);
});

test("a kerb of which nothing says how sure the model is of it is none", () => {
  for (const odd of [[NaN, NaN], [], [-Infinity, -Infinity], [-1, -1]]) {
    let most = 0;
    drive(6, { v: 12, told: () => null, car: (t) => ({ rightBlinker: t > 1.5 }), model: (t) => ({ laneLines: ASIDE.map(line), laneLineProbs: [0.05, 0.95, 0.95, 0.05], roadEdges: [line(-4), line(4)], roadEdgeStds: Math.abs(t - 2) < 0.026 ? odd : [2, 2] }),
      each: (view, t) => { if (t > 1) for (const rim of view.road.lines.rims) most = Math.max(most, rim.show); } });
    assert.equal(most, 0, `${odd}`);
  }
});

test("an older picture that comes right after a newer one does not turn the camera", () => { for (const back of [0.05, 1.05, 3]) {
  const auto = new AutoView(); let most = 0;
  drive(6, { v: 15, told: () => null, model: (t) => ({ timestampEof: (50 + t) * 1e9, position: line(0) }), also: (st, now, t) => { if (t > 2 && st.md) st.onModel({ laneLines: [-5.1, -1.7, 1.7, 5.1].map(line), laneLineProbs: [0.9, 0.9, 0.9, 0.9], roadEdges: [line(-8), line(8)], position: line((x) => 0.25 * x), timestampEof: (st.md.eof - back) * 1e9 }, now); },
    each: (view) => { auto.update({ kph: 54, reverse: false, width: 10.5, bend: 0, curve: curveAhead(view.way, view.speed, view.changing), speed: view.speed }, 1 / FPS); most = Math.max(most, Math.abs(auto.curve)); } });
  assert.ok(most < 0.5 * Math.PI / 180, `${back} s: ${most * 180 / Math.PI} degrees`);
} });

test("after a break an older picture does not bring back what was seen before; the comma that starts again counts", () => {
  for (const [eof, counts] of [[51.95, false], [3, true]]) {
    const st = new LiveState(), one = (at, p) => ({ timestampEof: at * 1e9, laneLines: [-5.1, -1.7, 1.7, 5.1].map(line), laneLineProbs: [0, p, p, 0], roadEdges: [], position: line(0) });
    st.onModel(one(52, 0.95), 10);
    st.onModel(one(eof, 0), 10.4); assert.ok(st.md.eof === 52 && st.rx.model === 10, `${eof}: just after it`);
    st.onModel(one(52, 0), 14); assert.ok(st.rx.model === 10, "the same one after a break");
    st.onModel(one(eof, 0), 14.1); assert.deepEqual([st.md.eof, st.rx.model, st.md.lp[1]], counts ? [eof, 14.1, 0] : [52, 10, 0.95]);
  }
});

test("the lines are there again as soon as the model is, also when the signal came on meanwhile", () => {
  let first = null;
  both(7, { v: 9, told: () => null, silent: (t) => (t > 2 && t < 3.3 ? ["modelV2"] : []), car: (t) => ({ rightBlinker: t > 3 && t < 6 }), model: () => ({ laneLines: ASIDE.map(line), laneLineProbs: [0.05, 0.95, 0.95, 0.05] }),
    each: (pretty, view, t) => { if (t > 3.3 && first === null && seen_(view, "ffsd").length === 2 && seen_(pretty, "pretty").length === 2) first = t; if (t > 4) assert.equal(seen_(view, "ffsd").length, 2, `${t.toFixed(2)} s`); } });
  assert.ok(first < 4, `at ${first} s`);
});

test("a line and kerbs that are seen only when the signal is on already join what was there", () => {
  let there = 0;
  both(6, { v: 15, told: () => null, car: (t) => ({ rightBlinker: t > 1.8 }), model: (t) => ({ laneLines: ASIDE.map(line), laneLineProbs: [0.05, 0.95, t < 2 ? 0.05 : 0.95, 0.05], roadEdges: [line(-6), line(6)], roadEdgeStds: t < 2 ? [2, 2] : [0.1, 0.1] }),
    each: (pretty, view, t) => {
      if (t > 1 && t < 2) assert.equal(seen_(view, "ffsd").length, 1);
      if (t < 4) return; there++;
      for (const [name, one] of [["ffsd", view], ["pretty", pretty]]) { const y = seen_(one, name); assert.ok(y.length === 2 && near(y[0], -2.2, 0.15) && near(y[1], 1.2, 0.15), `${name}, ${t.toFixed(2)} s: ${y}`); }
      const { rims, lanes } = view.road.lines; assert.equal(lanes, 0);
      rims.forEach((rim, i) => { const j = view.road.lines.along.findIndex((x) => x >= 5); assert.ok(rim.show > 0.9 && near(rim.dist[j], i ? 6.5 : 5.5, 0.4), `${i ? "right" : "left"} kerb, ${t.toFixed(2)} s: ${rim.show}, ${rim.dist[j]} m`); });
    } });
  assert.ok(there > 100);
});

test("lines that nobody sees any more go also while the signal is on, however seldom the model's pictures come", () => {
  for (const [v, lost] of [[8, () => false], [8, (t) => (t * 20) % 60 < 9], [8, (t) => (t * 20) % 10 >= 1], [15, (t) => (t * 20) % 11 >= 1]]) {
    const last = { ffsd: 0, pretty: 0 };
    both(14, { v, told: () => null, silent: (t) => (t > 2 && lost(Math.round(t * 20) / 20) ? ["modelV2"] : []), car: (t) => ({ rightBlinker: t > 1.8 }), model: (t) => ({ laneLines: ASIDE.map(line), laneLineProbs: t < 2 ? [0.9, 0.95, 0.95, 0.9] : [0.05, 0.05, 0.05, 0.05] }),
      each: (pretty, view, t) => { for (const [name, one] of [["ffsd", view], ["pretty", pretty]]) if (seen_(one, name).length) last[name] = t; } });
    assert.ok(last.ffsd > (v < 10 ? 4 : 2) && last.ffsd < 8 && last.pretty > 4 && last.pretty < 8, `${v} m/s, ${lost}: ${JSON.stringify(last)}`);
  }
});

test("a line that was told of as dashed and then as solid again stays solid when the signal comes on", () => {
  let bad = 0;
  drive(6, { told: () => null, types: (t) => [2, 2, t >= 1 && t < 2 ? 2 : 1, 2], car: (t) => ({ rightBlinker: t > 3 }), model: () => ({ laneLines: ASIDE.map(line), laneLineProbs: [0.05, 0.95, 0.95, 0.05] }), each: (view, t, _, input, st) => {
    if (t < 0.02) drive.keeper = new LaneKeeper();
    const out = drive.keeper.update(input, st, 50 + t, [2, 2, t >= 1 && t < 2 ? 2 : 1, 2]);
    if (t > 3.2) { assert.equal(out.held, true); if (out.lanes.find((l) => lateralAt(l.points, 5) > 0).style !== "solid") bad++; }
  } });
  assert.equal(bad, 0);
});

test("no line is drawn twice when a lane change round a bend is over", () => {
  for (const side of [1, -1]) {
    const road = bent(35 * side, 6, side); let least = 9, when = 0;
    both(11, { v: 6, told: () => null, model: road.model, car: (t) => ({ [side < 0 ? "leftBlinker" : "rightBlinker"]: t > 3 && t < 7 }), each: (pretty, _view, t) => {
      if (t < 2) return; const y = pretty.lanes.filter((l) => l.opacity > 0.2).map((l) => lateralAt(l.points, 1)).sort((a, b) => a - b);
      for (let i = 1; i < y.length; i++) if (y[i] - y[i - 1] < least) { least = y[i] - y[i - 1]; when = t; }
    } });
    assert.ok(least > 1.5, `${side}: ${least} m apart at ${when} s`);
  }
});

test("a picture of the model that counts for nothing does not turn the camera either", () => {
  const auto = new AutoView(); let most = 0;
  drive(6, { v: 15, told: () => null, silent: (t) => (t > 2 ? ["modelV2"] : []), model: (t) => ({ timestampEof: (50 + t) * 1e9, position: line(0) }), also: (st, now, t) => { if (t > 2) st.onModel({ laneLines: [-5.1, -1.7, 1.7, 5.1].map(line), laneLineProbs: [0.9, 0.9, 0.9, 0.9], roadEdges: [line(-8), line(8)], position: line((x) => 0.25 * x), timestampEof: 51.9 * 1e9, meta: { laneChangeState: 2, laneChangeDirection: 2 } }, now); },
    each: (view, t) => { auto.update({ kph: 54, reverse: false, width: 10.5, bend: 0, curve: curveAhead(view.way, view.speed, view.changing), speed: view.speed }, 1 / FPS); most = Math.max(most, Math.abs(auto.curve)); if (t > 2.2) assert.equal(view.changing, false); } });
  assert.ok(most < 0.5 * Math.PI / 180, `${most * 180 / Math.PI} degrees`);
});

test("with the signal left on the lane still gets its width", () => {
  const lanes = (w) => [-1.5, -0.5, 0.5, 1.5].map((k) => line(k * w)); let wide = null, apart = null;
  drive(9, { v: 12, told: () => null, car: (t) => ({ rightBlinker: t > 2 }), model: (t) => ({ laneLines: lanes(t < 2 ? 3.4 : 2.8), laneLineProbs: [0.9, 0.9, 0.9, 0.9], position: line(0) }), each: (view, t) => {
    if (t < 8.5) return; wide = view.road.lines.width; const at = linesOf.ffsd(view).map((l) => l.at).sort((a, b) => a - b), k = at.findIndex((v) => v > 0); apart = at[k] - at[k - 1]; } });
  assert.ok(near(wide, 2.8, 0.05) && near(apart, 2.8, 0.05), `${wide} m, drawn ${apart} m`);
});

test("that we change lanes is read from the model's message, and nothing else in it means that", () => {
  for (const [state, to, says] of [[0, 1, 0], [1, 2, 0], [2, 1, -1], [2, 2, 1], [3, 1, -1], [3, 2, 1], [2, 0, 0], ["laneChangeStarting", "left", -1], ["laneChangeFinishing", "right", 1], ["preLaneChange", "right", 0]]) assert.equal(changeOf({ laneChangeState: state, laneChangeDirection: to }), says, `${state} ${to}`);
  for (const meta of [undefined, null, {}]) assert.equal(changeOf(meta), 0);
  const st = new LiveState(), told = { laneLines: [-5, -2, 2, 5].map(line), laneLineProbs: [1, 1, 1, 1], roadEdges: [], position: line(0) };
  st.onModel({ ...told, meta: { laneChangeState: 2, laneChangeDirection: 1 } }, 1); assert.equal(st.md.change, -1);
  st.onModel(told, 1.1); assert.equal(st.md.change, 0);
});

test("roadMarks that go one lane over when we do: every line goes on without a step", () => {
  const at = (t) => W * glide(t, 2, 5), o = followed(1); let places = null;
  drive(9, { told: (t) => { const y = at(t), h = (at(t + 0.01) - y) / 0.15, own = Math.round(y / W); return { center: [-10, 0, 50, 100].flatMap((x) => [x, own * W - y - h * x]), lines: LINES.map((l) => ({ ...l, place: l.place - own })) }; }, model: changing(at, 1, 1.5, 7),
    each: (view, t) => { if (t < 1) return; o.see(linesOf.ffsd(view)); places = view.road.lines.tracks.map((k) => k.place); } });
  assert.equal(o.lost, 0); assert.ok(o.back < 0.05 && o.fast < 1.8 && near(o.y, -W / 2, 0.1), `${o.back} ${o.fast} ${o.y}`); assert.deepEqual(places, [-2, -1, 0, 1, 2]);
});

test("a car that only the blind spot's lamp tells of is never drawn into ours while we change lanes, and does not step to the side when we are over the line", () => {
  for (const side of [-1, 1]) {      // we go away from it: over into the lane on the other side
    const tracks = new Tracks(), lines = { width: W, lanes: 0, lat: 0, cos: 1, at: (value) => value, slopeAt: () => 0 }, at = (t) => -side * W * glide(t, 1, 4), clock = { v: 15 }; let least = 9, step = 0, was = null, end = 0;
    for (let i = 0; i <= 7 * FPS; i++) {
      const t = i / FPS, own = Math.round(at(t) / W); lines.lanes = own; lines.lat = own * W - at(t);
      const [car] = tracks.behind([{ key: "b", side: side < 0 ? 0 : 1, forward: -4 }], clock, t, i ? 1 / FPS : 0, lines), y = car.lateral * side;
      least = Math.min(least, y); if (was !== null) step = Math.max(step, Math.abs(y - was)); was = end = y;
    }
    assert.ok(least >= 2.6 - 1e-9, `${least} m from the middle of ours`); assert.ok(step < 0.08, `${step} m in one frame`); assert.ok(near(end, W, 0.02));
  }
});

// --- whom only the Jetson sees ---------------------------------------------------------------------------------------
/** roadMarks with others, [id, kind, x at first, y, speed, across], seen by a Jetson six times a second. */
const looks = (who, v = 15) => (t) => { const at = Math.floor(t / 0.15) * 0.15; return { othersEof: (50 + at) * 1e9, others: who.map(([id, kind, x, y, speed, across = 0, faces = 0]) => ({ id, kind, x: x + (speed - v) * at, y: y + across * at, speed, across, faces })).filter((o) => o.x > 0.5) }; };

test("a car without a radar and a camera of its own shows whom the Jetson sees, and they move evenly", () => {
  let was = null, worst = 0, last = null;
  drive(5, { stamped: true, told: looks([[1, "car", 30, 3.4, 17], [2, "truck", 50, -3.4, 15], [3, "ped", 90, 6, 0], [4, "moto", 20, -3.2, 16]]), each: ({ cars }, t) => {
    if (t < 1.5) return;
    last = cars.filter((c) => c.opacity > 0.9); const one = last.find((c) => c.kind === "car");
    assert.ok(one, `no car at ${t}`); if (was !== null) worst = Math.max(worst, Math.abs((one.forward - was) * FPS - 2)); was = one.forward;
  } });
  assert.deepEqual(last.map((c) => c.kind).sort(), ["car", "moto", "ped", "truck"]);
  assert.ok(Math.abs(was - 40) < 1.5 && worst < 1, `${was} m, ${worst} m/s off`);
});

test("whom a sensor knows is there once, where the sensor says; when it loses him he goes on", () => {
  let most = 0, least = 9, at = 0;
  const lead = { leadOne: { status: true, dRel: 30, vRel: 0, vLead: 15, yRel: 0, radar: true } };
  drive(6, { stamped: true, told: looks([[1, "car", 35, 0.2, 15], [2, "car", 34, 3.5, 15]]), also: (st, now, t) => st.onRadar(t < 4 ? lead : { leadOne: { status: false } }, now), each: ({ cars }, t) => {
    if (t < 1.5) return;
    const there = cars.filter((c) => c.opacity > 0.05); most = Math.max(most, there.length); least = Math.min(least, cars.filter((c) => c.opacity > 0.6).length);
    if (t < 4) at = there.find((c) => Math.abs(c.lateral) < 1.5).forward;
  } });
  assert.deepEqual([most, least], [2, 2]); assert.ok(at > 30 && at < 33.5, `${at}`);
});

test("one the Jetson tells badly is left out alone, and what is old is no news", () => {
  for (const bad of [{ speed: 400 }, { across: -200 }, { kind: "ufo" }, { x: -3 }, { y: 99 }]) {
    let last = null; const say = looks([[1, "car", 30, 3.4, 15]]);
    drive(2, { stamped: true, told: (t) => { const m = say(t); return { ...m, others: [{ ...m.others[0], id: 9, ...bad }, ...m.others] }; }, each: ({ cars }) => { last = cars; } });
    assert.deepEqual(last.map((c) => [c.kind, Math.round(c.lateral)]), [["car", 3]], JSON.stringify(bad));
  }
  let last = null; drive(4, { stamped: true, told: (t) => looks([[1, "car", 30, 3.4, 15]])(Math.min(t, 2)), each: ({ cars }) => { last = cars; } });
  assert.equal(last.length, 0);
});

test("one that is no number is left out alone too, and what the road looks like still comes", () => {
  for (const bad of [{ speed: NaN }, { x: Infinity }, { across: NaN }]) {
    let last = null, seen = null; const say = looks([[1, "car", 30, 3.4, 15]]);
    drive(3, { stamped: true, told: (t) => { const m = say(t); return t < 1 ? m : { ...m, others: [{ ...m.others[0], id: 9, ...bad }, ...m.others] }; }, each: ({ cars }, t, _m, _i, st) => { last = cars; seen = st.rx.roadMarks - 50; } });
    assert.equal(last.length, 1, JSON.stringify(bad)); assert.ok(seen > 2.8, `${seen}`);
  }
});

test("a picture that is still to come tells of nobody", () => {
  let most = 0; const say = looks([[1, "car", 30, 3.4, 15]]);
  drive(3, { stamped: true, told: (t) => { const m = say(t); return { ...m, othersEof: m.othersEof + 100e9 }; }, each: ({ cars }, _t, _m, input) => { most = Math.max(most, cars.length, input.cars.length); } });
  assert.equal(most, 0);
});

test("two in one picture are two: beside the one we follow, and a motorcycle beside a car", () => {
  const lead = { leadOne: { status: true, dRel: 28, vRel: 0, vLead: 15, yRel: 0, radar: true } };
  for (const turn of [(all) => all, (all) => all.reverse()]) {
    let last = null;
    drive(3, { stamped: true, told: looks(turn([[1, "car", 29.52, 0, 15], [2, "car", 40, 1.8, 15]])), also: (st, now) => st.onRadar(lead, now), each: ({ cars }) => { last = cars.filter((c) => c.opacity > 0.9); } });
    assert.equal(last.length, 2, "beside the lead");
    drive(3, { stamped: true, told: looks(turn([[1, "car", 32, 0, 15], [2, "moto", 33.5, 1.95, 15]])), each: ({ cars }) => { last = cars.filter((c) => c.opacity > 0.9); } });
    assert.deepEqual(last.map((c) => c.kind).sort(), ["car", "moto"]);
  }
});

test("nobody is turned round for a moment's sake, and nobody turns on the spot", () => {
  // the Jetson takes one who stands there for one that comes toward us, for 0.3 s; then he does come toward us
  const say = (t) => looks([[1, "car", 30, -3.4, 0, 0, (t > 2 && t < 2.3) || t > 4 ? -1 : 1], [2, "car", 25, 3.4, 0.5, 0.4, 1]], 0)(t);
  let was = null, spun = 0, early = 0, late = null;
  drive(6, { v: 0, stamped: true, told: say, each: ({ cars }, t) => {
    if (t < 1.5) return;
    const one = cars.find((c) => c.lateral < 0), two = cars.find((c) => c.lateral > 0); if (!one || !two) return;
    if (t < 4) early += one.oncoming === undefined ? 0 : +one.oncoming; late = one.oncoming;
    if (was !== null) spun = Math.max(spun, Math.abs(one.heading - was[0]), Math.abs(two.heading - was[1])); was = [one.heading, two.heading];
  } });
  assert.equal(early, 0); assert.equal(late, true); assert.ok(spun * FPS < 0.2, `${spun * FPS} rad/s`); assert.ok(Math.abs(was[1]) < 0.1);
});

test("one that stands across our way is drawn so", () => {
  let last = null;
  drive(3, { v: 0, stamped: true, told: looks([[1, "car", 14, -1, 0, 0, 0]], 0), each: ({ cars }) => { last = cars; } });
  assert.equal(last.length, 1); assert.ok(near(Math.abs(last[0].heading), Math.PI / 2, 0.05), `${last[0].heading}`);
});

test("pretty mode gives each one his own, whoever is told first, and moves them on across as well", () => {
  const seen = (others, { lead = null, told = 50, eof = 50, v = 15, now = 50.02 } = {}) => {
    const st = new LiveState(); st.advance(50); st.onCarState({ vEgo: v, vEgoCluster: v, gearShifter: "drive" }, 50, 0);
    st.onModel({ laneLines: [-5.1, -1.7, 1.7, 5.1].map(line), laneLineProbs: [0.9, 0.9, 0.9, 0.9], roadEdges: [line(-8), line(8)], position: line(0) }, 50);
    if (lead) st.onRadar({ leadOne: { status: true, dRel: lead, vRel: 0, vLead: v, yRel: 0, radar: true } }, 50);
    st.onRoadMarks({ valid: true, timestampEof: told * 1e9, othersEof: eof * 1e9, others }, 50);
    return prettyInput(st, now, [2, 2, 2, 1], 0, {}, null).cars;
  };
  const two = [{ id: 1, kind: "car", x: 31.6, y: 0, speed: 15, across: 0, faces: 1 }, { id: 2, kind: "car", x: 43, y: 1.85, speed: 15, across: 0, faces: 1 }];
  for (const others of [two, [...two].reverse()]) assert.deepEqual(seen(others, { lead: 30 }).map((c) => c.key).sort(), ["L1", "j2"]);
  const [he] = seen([{ id: 9, kind: "car", x: 15, y: 0, speed: 0, across: 5, faces: 0 }], { eof: 49.6, v: 0, now: 50 });
  assert.ok(near(he.lateral, 2, 0.05), `${he.lateral}`);
  assert.deepEqual([1, 0, -1].map((faces) => seen([{ ...two[1], speed: -1, faces }])[0].speed > 0), [true, true, false]);
});

test("pretty mode shows them too, and nobody twice", () => {
  const st = new LiveState(); st.advance(50); st.onCarState({ vEgo: 15, vEgoCluster: 15, gearShifter: "drive" }, 50, 0);
  st.onModel({ laneLines: [-5.1, -1.7, 1.7, 5.1].map(line), laneLineProbs: [0.9, 0.9, 0.9, 0.9], roadEdges: [line(-8), line(8)], position: line(0) }, 50);
  st.onRadar({ leadOne: { status: true, dRel: 30, vRel: 0, vLead: 15, yRel: 0, radar: true } }, 50);
  const others = [[1, "car", 34, 0.2, 15], [2, "truck", 34, 3.5, 15], [3, "car", 40, -3.5, -12], [4, "ped", 12, 5, 0]].map(([id, kind, x, y, speed]) => ({ id, kind, x, y, speed, across: 0 }));
  st.onRoadMarks({ valid: true, timestampEof: 50e9, othersEof: 49.9e9, others }, 50);
  const cars = prettyInput(st, 50.02, [2, 2, 2, 1], 0, {}, null).cars.map((c) => [c.key, c.kind, Math.round(c.lateral) + 0, Math.sign(c.speed)]).sort();
  assert.deepEqual(cars, [["L1", "car", 0, 1], ["j2", "truck", 4, 1], ["j3", "car", -3, -1], ["j4", "ped", 5, 1]]);  // L1: the radar's, and 1 is him
  assert.equal(prettyInput(st, 51, [2, 2, 2, 1], 0, {}, null).cars.filter((c) => c.key.startsWith("j")).length, 0);
});

test("one who crosses our way looks where he goes, however fast that is, and turns into our road only when he drives along it", () => {
  const faces = ({ heading, oncoming }) => heading + (oncoming ? Math.PI : 0), off = (car, way) => { const d = faces(car) - way; return Math.abs(Math.atan2(Math.sin(d), Math.cos(d))) / Math.PI * 180; };
  for (const side of [-1, 1]) for (const across of [0.5, 1.5, 1.9, 2.1, 2.9, 3.1, 3.5, 4.5, 6]) {
    let worst = 0, seen = 0;
    drive(2.4, { v: 0, stamped: true, told: looks([[1, "car", 20, -1.3 * across * side, 0, across * side, 0]], 0), each: ({ cars }) => { for (const car of cars) if (car.opacity > 0.05) { seen++; worst = Math.max(worst, off(car, side * Math.PI / 2)); } } });
    assert.ok(seen > 60, `${seen}`); assert.ok(worst < 6, `${across * side} m/s across: ${worst.toFixed(1)} degrees off`);
  }
  // he sets off slowly: never by way of where the road goes
  let least = 90; const u = (t) => 1 + 1.2 * t, to = (t) => -7 + t + 0.6 * t * t;
  drive(4, { v: 0, stamped: true, told: (t) => { const at = Math.floor(t / 0.15) * 0.15; return { othersEof: (50 + at) * 1e9, others: [{ id: 1, kind: "car", x: 20, y: to(at), speed: 0, across: u(at), faces: 0 }] }; }, each: ({ cars }) => { for (const car of cars) if (car.opacity > 0.05) least = Math.min(least, 90 - off(car, Math.PI / 2)); } });
  assert.ok(least > 84, `${least}`);
  // and along the road at speed he looks along it, told or not
  let last = null; drive(3, { v: 8, stamped: true, told: looks([[1, "car", 25, 3.4, 8, 0, 0]], 8), each: ({ cars }) => { last = cars; } });
  assert.ok(last.length === 1 && off(last[0], 0) < 3, `${last[0]?.heading}`);
});

test("only the lanes are counted from another one of them: nobody moves to the side for that", () => {
  const W = 3.4, over = 1.8, lines = (own) => [-3, -2, -1, 0, 1, 2].map((place) => ({ place: place - own, style: "dashed", color: "white", alpha: 1, edge: false }));
  for (const way of [-1, 1]) for (const [y, speed, faces] of [[-5.1, -12, -1], [5.1, 15, 1], [-5.4, 15, 1]]) {
    let least = 99, most = -99, seen = 0; const say = looks([[1, "car", speed < 0 ? 85 : 25, y, speed, 0, faces]]);
    drive(5, { stamped: true, told: (t) => ({ ...say(t), center: [-10, 0, 50, 100].flatMap((x) => [x, (t < over ? -way : way) * W / 2]), lines: lines(t < over ? 0 : way) }),
      each: ({ cars }, t) => { if (t < over - 0.3 || t > 3) return; for (const car of cars) if (car.forward > 2) { seen++; least = Math.min(least, car.lateral); most = Math.max(most, car.lateral); } } });
    assert.ok(seen > 60, `${seen}`); assert.ok(most - least < 0.05, `at ${y} m, we ${way}: ${(most - least).toFixed(3)} m to the side`);
  }
});

test("whom a picture shows that is later than the road's own nobody tells of yet, as on the clusters", () => {
  const say = looks([[1, "car", 30, 3.4, 15]]), most = (later) => { let n = 0; drive(3, { stamped: true, told: (t) => ({ ...say(t), othersEof: (50 + t + later) * 1e9, madeAt: (50 + t + 0.2) * 1e9 }), each: ({ cars }, _t, _m, input) => { n = Math.max(n, cars.length, input.cars.length); } }); return n; };
  assert.deepEqual([0.1, 0.01, 0, -0.1, -0.8].map(most), [0, 0, 1, 1, 0]);
});
