import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import * as M from "../src/features/drive/contents/traverse_live/pretty_model.js";
import * as R from "../src/features/drive/contents/traverse_live/pretty_marks.js";
import { pathLeft } from "../src/features/drive/contents/traverse_live/pretty_sides.js";
import { PrettyRenderer, prettyInput } from "../src/features/drive/contents/traverse_live/pretty_view.js";
import { beamLight } from "../src/features/drive/contents/traverse_live/pretty_ego.js";
import { LiveState } from "../src/features/drive/contents/traverse_live/state.js";
import { PRETTY_SERVICES, RAW_SERVICES, TraverseLiveLink, eventTime } from "../src/features/drive/contents/traverse_live/link.js";
import "../js/realtime/raw_capnp.js";

// Real cereal bytes from pycapnp with this repository's schema (2026-12-28).
const OTHERS_BASE64 = "AAAAACMAAAAAAAAAAgABAADyBSoBAAAAhgAAAAAAAAAAAAAABQANAGMAAAABAAAAgAELJwEAAAAAAEBAAAAAAAAAAAAAAAAAADAaHgEAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABAAAAZwAAABAAAAADAAAAcBEBAAEAAQAAAAJCAABgwAAAREEAAAA/BwAAAAMAAAAAAAxBAACIQAAAAL8AAKC/CAAAAAAA/wAAAMA/AAAAAAAAAAAAAAAACQAAAAIAAAAAAKBBAAAAQAAAoEAAAAAA";
const BESIDE_BASE64 = "AAAAABcAAAAAAAAAAgABAADyBSoBAAAAhgAAAAAAAAAAAAAABgANAAAAAAANAAAAgAELJwEAAAAAAEBAAAAAAAAAAAAAAAAAAAAAAAAAAAAAERAkAQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA";
const OTHERS_BASE64 = "AAAAACMAAAAAAAAAAgABAADyBSoBAAAAhgAAAAAAAAAAAAAABQANAGMAAAABAAAAgAELJwEAAAAAAEBAAAAAAAAAAAAAAAAAADAaHgEAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABAAAAZwAAABAAAAADAAAAcBEBAAEAAAAAAAJCAABgwAAAREEAAAA/BwAAAAMAAAAAAAxBAACIQAAAAL8AAKC/CAAAAAAAAAAAAMA/AAAAAAAAAAAAAAAACQAAAAIAAAAAAKBBAAAAQAAAoEAAAAAA";
const ROAD_MARKS_BASE64 = "AAAAADoAAAAAAAAAAgABAADyBSoBAAAAhgAAAAAAAAAAAAAABAAFAAcAAAABBAIAgAELJwEAAAAAAEhBAAAAvgAAWEAAAAAAJQAAAE8AAABxAAAAZwAAAKEAAAA3AAAABQAAAEQAAAARAAAAFAAAAAAAIMEAAIA+AAAAAAAAAD4AAEhCAAAAPwAAyEIAAABAAACcQQAAxEEMAAAAAgABAAMAAAAAAAAAAABAPwAAAAAZAAAARAAAAHARAQABAAEAAACAPwAAAAAdAAAANAAAAAkAAAADAAIAAAAAPwAAAAAdAAAANAAAAAAAoEEAAEDAAADAQQAAQMAAAMBBAAAgwAAAoEEAACDAAACIQQAAYMAAAIxBAABgwAAAjEEAAGBAAACgQAAAgL8AAMBAAAAAAAAA4EAAAIC/GAAAAAIAAAD9AQAAAAAAAAAAAD8AAAAA/wACAAEAAAAAAIA/AAAAAAAAAQAAAAAAAACAPwAAAAABAAMAAAAAAAAAgD8AAAAAAgAEAAIAAAAAAIA+AAAAAAMBAAAAAAAAAACAPwAAAAAIAAAAAwAAACwBAAAAAEhBAADgP83MTD8AAIA/AQAAAC0BAAAAAEDAAACowAAAID8AAAA/AAAAAA==";
const BARE_BASE64 = "AAAAAA0AAAAAAAAAAgABAADyBSoBAAAAhgAAAAAAAAAAAAAABAAFAAAAAAABAAAAAAAAAAAAAAAAAEBAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA==";      // five lane lines, two posts, lane 2 of 4
const PLAN_BASE64 = "AAAAACQAAAAAAAAAAgABAADyBSoBAAAAFwAAAAAAAAAAAAAAGQAHAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAIAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA=";      // trafficState 1, signalObservationColor 2
const NAVI_BASE64 = "AAAAABsAAAAAAAAAAgABAADyBSoBAAAAagAAAAAAAAAAAAAAAwALAAAAAQAAAAAAAAAAAAAAAAAA8gUqAQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADAAAAAMAAgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAHCBEAKgAAAAkABQAAAAAAEAAAAAAAAAAEAAAABAAAAAAAAAAAAAAAAQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAChr7gAAAAA=";
const EDGES_BASE64 = "AAAAAB0AAAAAAAAAAgABAADyBSoBAAAAhgAAAAAAAAAAAAAABAAJAAAAAAABAAAAgAELJwEAAAAAAAAAAAAAAAAAWEAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAFQAAADQAAAAdAAAAFAAAAB0AAAAcAAAAIQAAABwAAAAlAAAAHAAAACkAAAAcAAAAAAAgwQAAgD4AAAAAAAAAPgAASEIAAAA/AACAPwAAAEAAAJBAAACgQAAAqEAAAAAAAACAPwAAAD8AAAAAAAAAAAAAAEEAAAhBAAAQQQAAAAAAAAAAAACAPgAAgD8AAAAA";      // three points of the middle and the road's ends there
const SIDES_BASE64 = "AAAAAC4AAAAAAAAAAgABAADyBSoBAAAAhgAAAAAAAAAAAAAABAAMAAAAAAABAAAAAAAAAAAAAAAAAGBAAAAAAAAAAAAAAFVCAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAFQAAAFcAAAAFAAAAFAAAAAUAAAAkAAAAAAAoQQAAekQAAKBBAAACQgAAIEIAAHpECAAAAAIAAwBxEQEAAABAPwEAAAAAAAAAHQAAADQAAAAlAAAANAAAAC0AAAAkAAAAAgAAAAAAgD8AAAAAAAAAACkAAAAkAAAALQAAACQAAAAAAAAAAAAAAAAAIEEAABDBAABgQQAAIMEAAHBBAABgwQAA8EEAABDBAADQQQAAIMEAAMhBAABgwQAAAEEAAAAAAAAAQgAAAD8AAKBBAAAQQQAAsEEAAEBBAAAAQgAAEEEAAPBBAABAQQ==";      // a road to the left, one to the right, the end of ours
const bytes = (b64) => Uint8Array.from(Buffer.from(b64, "base64"));
const near = (a, b, eps = 1e-6) => Math.abs(a - b) <= eps;

const XS = Array.from({ length: 33 }, (_, i) => i * 3);
const flat = (y) => ({ x: XS, y: XS.map(() => y) });
const rect = (x0, x1, y0, y1) => [x0, y0, x1, y0, x1, y1, x0, y1];
const line = (place, style, color = "white", edge = false, alpha = 1) => ({ place, style, color, alpha, edge });
/** A road as the comma tells it: the middle of our lane is `y` metres to the right of the car, `bend(x)` more ahead. */
const W = 3.4;
const straight = (y = 0, bend = () => 0) => { const c = []; for (let x = -10; x <= 100; x += 5) c.push(x, y + bend(x)); return c; };
const road = (lines, over = {}) => ({ lines, laneWidth: W, center: straight(), open: [], ...over });
/** The four-lane road of the example picture, we in the second lane, the oncoming side with its two beyond the yellow lines. */
const CITY = [line(-3, "solid", "white", true), line(-2, "dashed"), line(-1, "doubleSolid", "yellow"), line(0, "dashed"), line(1, "dashed"), line(2, "solid", "blue"), line(3, "solid", "white", true)];
/** What is drawn of the lines: { solid, dash: [[from, to, strength], ...], strokes: [[color, alpha, offset, dashed], ...] }. */
const spans = (list, n) => Array.from({ length: n / 3 }, (_, i) => [list[3 * i], list[3 * i + 1], list[3 * i + 2]]);
const drawn = (l) => ({ solid: spans(l.solid, l.solids), dash: spans(l.dash, l.dashes), strokes: l.strokes.map((o) => [o.color, o.alpha, Math.round(o.off * 100) / 100, o.dashed]) });

/** What the live link hands on for [[service, base64], ...] as /ws/viz frames. */
function receive(list) {
  const got = {}, link = new TraverseLiveLink({ raw: (svc, d, _, made) => { got[svc] = d; got[`${svc} made`] = made; } }, { decoder: () => globalThis.CarrotRawCapnp });
  for (const [service, b64] of list) {
    const name = new TextEncoder().encode(service), payload = bytes(b64), frame = new Uint8Array(1 + name.length + payload.length);
    frame[0] = name.length; frame.set(name, 1); frame.set(payload, 1 + name.length);
    link.onRaw(frame, 1);
  }
  return got;
}

/** A drive: messages at 10 Hz, frames at 60 Hz, everything on the road carried by the car's real motion. */
class Drive {
  constructor() { this.st = new LiveState(); this.sm = new M.PrettySmoother(); this.road = new R.RoadPaint(); this.memo = {}; this.t = 100; this.s = 0; this.next = 0; this.v = 0; }
  /** msg(s): the roadMarks message when the car has driven s metres, or null for none. */
  frame(msg, { v = 10, yawRate = 0, plan = null, send = true, dt = 1 / 60, engaged = true } = {}) {
    this.t += dt; this.s += v * dt; this.v = v;
    const { st, t } = this;
    if (t >= this.next) {
      this.next = t + 0.1;
      st.onCarState({ vEgo: v, aEgo: 0, gearShifter: "drive", vEgoCluster: v, cruiseState: { enabled: engaged } }, t);
      st.onSelfdrive({ enabled: engaged }, t);
      st.onCarControl({ latActive: engaged, longActive: engaged }, t);
      st.onModel({ laneLines: [flat(-5.2), flat(-1.75), flat(1.75), flat(5.2)], laneLineProbs: [0.8, 0.9, 0.9, 0.8], roadEdges: [flat(-7), flat(7)], position: flat(0) }, t);
      if (plan) st.onLongitudinalPlan({ trafficState: plan.traffic ?? 0, signalObservationColor: plan.observed ?? 0 }, t);
      const m = send ? msg?.(this.s) : null;
      if (m) st.onRoadMarks({ valid: true, timestampEof: 0, speed: v, yawRate, marks: [], ...m }, t);
    }
    const input = prettyInput(st, t, [2, 2, 2, 2], 0, this.memo);
    const view = this.sm.update(input, t);
    view.road = this.road.update(input.road, view, t);
    return view;
  }
  run(seconds, msg, opt) { let v; for (let i = 0; i < Math.round(seconds * 60); i++) v = this.frame(msg, opt); return v; }
}
const crosswalk = (at, n = 7) => Array.from({ length: n }, (_, i) => ({ id: 10 + i, kind: "crosswalk", color: "white", alpha: 1, xy: rect(at, at + 4, -4.9 + 1.5 * i, -4.4 + 1.5 * i) }));

test("roadMarks, the plan's light and the navigation's seconds decode from the comma's own bytes", () => {
  const got = receive([["roadMarks", ROAD_MARKS_BASE64], ["longitudinalPlan", PLAN_BASE64], ["carrotNavi", NAVI_BASE64]]);
  // written before a line could begin, end or bend: that is not read out of the line after it
  assert.ok(got.roadMarks.lines.length > 1);
  for (const { begin, end, bends } of got.roadMarks.lines) assert.deepEqual([begin, end, [...bends]], [0, 0, []]);
  const rm = got.roadMarks;
  assert.deepEqual([rm.valid, rm.speed, rm.yawRate, Number(rm.timestampEof)], [true, 12.5, -0.125, 4950000000]);
  assert.deepEqual(rm.marks.map((m) => [m.id, m.kind, m.color, m.alpha, m.xy.length]), [[3, "crosswalk", "white", 0.75, 8], [70000, "stopLine", "yellow", 1, 6], [9, "symbol", "blue", 0.5, 6]]);
  assert.deepEqual([...rm.marks[0].xy], [20, -3, 24, -3, 24, -2.5, 20, -2.5]);
  assert.deepEqual(rm.lines.map((l) => [l.place, l.style, l.color, l.alpha, l.edge]), [[-3, "solid", "white", 0.5, true], [-1, "doubleSolid", "yellow", 1, false],
    [0, "dashed", "white", 1, false], [1, "solidDashed", "white", 1, false], [2, "dashedSolid", "blue", 0.25, false], [3, "solid", "white", 1, true]]);
  assert.deepEqual([rm.laneWidth, [...rm.center], [...rm.open]], [3.375, [-10, 0.25, 0, 0.125, 50, 0.5, 100, 2], [19.5, 24.5]]);
  assert.deepEqual([rm.laneCount, rm.laneIndex], [4, 2]);
  assert.deepEqual(rm.posts.map((p) => [p.id, p.x, p.y, Math.round(p.height * 1000) / 1000, p.alpha, p.striped]), [[300, 12.5, 1.75, 0.8, 1, true], [301, -3, -5.25, 0.625, 0.5, false]]);
  const ends = receive([["roadMarks", EDGES_BASE64]]).roadMarks;
  assert.deepEqual([[...ends.center], [...ends.open], [...ends.leftEdge], [...ends.leftEdgeAlpha], [...ends.rightEdge], [...ends.rightEdgeAlpha], ends.madeAt],
    [[-10, 0.25, 0, 0.125, 50, 0.5], [1, 2], [4.5, 5, 5.25], [1, 0.5, 0], [8, 8.5, 9], [0, 0.25, 1], 5e9]);
  const met = receive([["roadMarks", SIDES_BASE64]]).roadMarks;
  assert.deepEqual(met.sides.map((s) => [s.id, s.alpha, [...s.near], [...s.far], s.centerLine, [...(s.inner || [])]]), [
    [70001, 0.75, [10, -9, 14, -10, 15, -14], [30, -9, 26, -10, 25, -14], true, [8, 0, 32, 0.5]], [2, 1, [20, 9, 22, 12], [32, 9, 30, 12], false, []]]);
  assert.deepEqual([[...met.leftOpen], [...met.rightOpen], met.roadEnd], [[10.5, 1000], [20, 32.5, 40, 1000], 53.25]);
  const seen = receive([["roadMarks", OTHERS_BASE64]]).roadMarks;
  assert.deepEqual([Number(seen.othersEof), seen.others.map((o) => [o.id, o.kind, o.x, o.y, o.speed, o.across, o.faces])],
    [4800000000, [[70000, "truck", 32.5, -3.5, 12.25, 0.5, 1], [7, "ped", 8.75, 4.25, -0.5, -1.25, 0], [8, "car", 1.5, 0, 0, 0, -1], [9, "moto", 20, 2, 5, 0, 0]]]);
  for (const old of [rm, ends, met]) assert.equal(Number(old.othersEof), 0, "from a comma that does not know of them yet: what lies behind is no time");
  const beside = receive([["roadMarks", BESIDE_BASE64]]).roadMarks;
  assert.deepEqual([Number(beside.besideEof), beside.leftBeside, beside.rightBeside], [4900000000, false, true]);
  const bare = receive([["roadMarks", BARE_BASE64]]).roadMarks;
  assert.deepEqual([bare.valid, bare.speed, bare.laneCount, bare.laneWidth, bare.lines?.length ?? 0, bare.center?.length ?? 0, bare.posts?.length ?? 0], [true, 3, 0, 0, 0, 0, 0]);
  assert.deepEqual([got.longitudinalPlan.trafficState, got.longitudinalPlan.signalObservationColor], [1, 2]);
  const s = got.carrotNavi.trafficSignal;
  assert.deepEqual([s.present, s.redRemainSec, s.leftRemainSec, s.greenRemainSec, s.uiCounterValid, s.uiCounterRemainSec, s.distanceM], [true, 17, 9, 5, true, 16, 42]);
  // the lamp was received a second before this message went out: a second is already gone
  const told = R.naviSignal(got.carrotNavi, 50, 50.1); assert.deepEqual({ ...told, at: Math.round(told.at * 10) / 10 }, { lamp: "red", seconds: 16, distance: 42, at: 49, made: s.receivedMonoTimeNanos * 1e-9 }, "told a second before it was sent");
  assert.equal(R.naviSignal(got.carrotNavi, 50, 52), null, "an old lamp is not shown");
  assert.ok(got["longitudinalPlan made"] > 0 && got["longitudinalPlan made"] === eventTime(bytes(PLAN_BASE64)), "when the plan was made, by the same clock");
  // not in the list the raw fallback asks for: only /ws/viz?navi=1 sends them
  for (const name of PRETTY_SERVICES) assert.ok(!RAW_SERVICES.includes(name));
});

test("between messages the marks move with the car, and stay put on the road when a message comes", () => {
  const d = new Drive(), msg = (s) => ({ marks: crosswalk(50 - s) });
  d.run(1, msg, { v: 12 });
  let last = null, worst = 0;
  for (let i = 0; i < 120; i++) {
    const m = d.frame(msg, { v: 12 }).road.marks[0];
    if (last !== null) worst = Math.max(worst, Math.abs(last - m.x0 - 12 / 60));
    last = m.x0;
  }
  assert.ok(worst < 0.02, `every frame moves them one frame's drive, off by ${worst.toFixed(4)} m at most`);
  assert.ok(near(last, 50 - d.s, 0.25), `${last} against ${50 - d.s}`);
});

test("turning left between messages swings what is ahead to the right", () => {
  const d = new Drive(), msg = () => ({ marks: [{ id: 1, kind: "stopLine", color: "white", alpha: 1, xy: rect(20, 20.4, -2, 2) }] });
  d.run(0.5, msg, { v: 0, yawRate: 0.2 });
  const seen = Math.round(d.st.rx.roadMarks * 1000), mid = (v) => (v.road.marks[0].y0 + v.road.marks[0].y1) / 2;
  let v = d.frame(msg, { v: 0, yawRate: 0.2, send: false });
  const y = mid(v);
  for (let i = 0; i < 5; i++) v = d.frame(msg, { v: 0, yawRate: 0.2, send: false });
  assert.equal(Math.round(d.st.rx.roadMarks * 1000), seen);
  assert.ok(mid(v) - y > 0.15, `moved right by ${mid(v) - y}`);
});

test("no message for half a second, or an invalid one: the marks fade out and nothing extra is left to draw", () => {
  for (const off of [{ send: false }, "invalid"]) {
    const d = new Drive(), msg = () => ({ marks: crosswalk(30), ...road(CITY) });
    const v = d.run(1.5, msg, { v: 0 });
    assert.ok(v.road.marks.length === 7 && v.road.lines.show === 1);
    const gone = off === "invalid" ? () => ({ ...msg(), valid: false }) : msg, opt = { v: 0, ...(off === "invalid" ? {} : off) };
    if (off !== "invalid") assert.equal(d.run(0.4, gone, opt).road.marks.length, 7, "a short gap is ridden out");
    assert.equal(d.run(1.2, gone, opt).road, null);
  }
});

test("a mark fades in, a corrected place is reached gently, and broken outlines are left out", () => {
  const d = new Drive();
  d.run(0.5, () => ({}), { v: 0 });
  let v = d.run(0.15, () => ({ marks: crosswalk(30) }), { v: 0 });
  assert.ok(v.road.marks[0].alpha > 0.05 && v.road.marks[0].alpha < 0.8);
  d.run(1, () => ({ marks: crosswalk(30) }), { v: 0 });
  const place = [];
  for (let i = 0; i < 12; i++) place.push(d.frame(() => ({ marks: crosswalk(30.8) }), { v: 0 }).road.marks[0].x0);
  const steps = place.slice(1).map((x, i) => x - place[i]);
  assert.ok(Math.max(...steps) < 0.12, `no jump: ${Math.max(...steps)}`);
  assert.ok(place[11] > 30.4);
  v = d.run(1, () => ({ marks: [{ id: 1, kind: "arrow", color: "white", alpha: 1, xy: [1, 2, 3] }, { id: 2, kind: "arrow", color: "white", alpha: 1, xy: [] }, { id: 3, kind: "arrow", color: "white", alpha: 1, xy: rect(5, 8, 0, 1) }] }), { v: 0 });
  assert.deepEqual(v.road.marks.map((m) => m.kind), ["arrow"]);
});

test("our own lane's arrow fades before we drive over it, one in the next lane does not", () => {
  const d = new Drive(), arrow = (id, y) => (s) => ({ id, kind: "arrow", color: "white", alpha: 1, xy: rect(40 - s, 45 - s, y - 0.4, y + 0.4) }), seen = new Map();
  const msg = (s) => ({ ...road(CITY), marks: [arrow(1, 0.3)(s), arrow(2, -W)(s)] });
  for (let i = 0; i < 60 * 5; i++) for (const m of d.frame(msg, { v: 10 }).road?.marks || []) { const own = Math.abs(m.y0 + m.y1) < 2, at = seen.get(own) || []; at.push([m.x0, m.alpha]); seen.set(own, at); }
  const own = seen.get(true), last = own[own.length - 1][0], from = M.FRONT_M + 3;
  assert.ok(own.every(([x, a]) => x < from + 0.4 || x > 36 || a > 0.99) && last < from && last > from - 0.35 * 10 - 0.4, `gone at ${last} m`);
  assert.ok(seen.get(false).some(([x, a]) => x < 0 && a > 0.99));
});

test("every line runs beside the middle of our lane, in its own kind and color, and the model's lines are gone", () => {
  const bend = (x) => 0.002 * x * x, l = new Drive().run(2, () => road(CITY, { center: straight(0.3, bend) }), { v: 0 }).road.lines;
  assert.equal(l.show, 1);
  assert.deepEqual([l.left, l.right, l.ends(-1), l.ends(1)], [-3, 3, 1, 1]);
  const D = R.DOUBLE_OFFSET_M, at = (p, d = 0) => Math.round(((p - 0.5) * W + d) * 100) / 100;
  assert.deepEqual(drawn(l).strokes, [["white", 1, at(-3), false], ["white", 1, at(-2), true], ["yellow", 1, at(-1, -D), false], ["yellow", 1, at(-1, D), false],
    ["white", 1, at(0), true], ["white", 1, at(1), true], ["blue", 1, at(2), false], ["white", 1, at(3), false]]);
  // side by side: the shortest way from one line to the next is the lane's width, in a bend too
  const vp = { cx: 0, horizon: 0, focal: 1, camH: 1 }, points = (d) => {
    const out = [], put = (x, y) => { const depth = 1 / y; out.push([depth - M.Z_NEAR, x * depth]); };
    l.trace({ moveTo: put, lineTo: put, closePath() {} }, vp, -5, 60, d, d); return out.slice(0, out.length / 2);
  };
  const own = points(0), next = points(W);
  for (const [x, y] of own) assert.ok(near(y, 0.3 + bend(x), 0.05), `${x}: ${y}`);
  for (const [x, y] of next.filter(([x]) => x > 5 && x < 50)) {
    let best = Infinity;
    for (let i = 1; i < own.length; i++) {
      const [ax, ay] = own[i - 1], [bx, by] = own[i], t = Math.max(0, Math.min(1, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2)));
      best = Math.min(best, Math.hypot(x - ax - t * (bx - ax), y - ay - t * (by - ay)));
    }
    assert.ok(near(best, W, 0.04), `${x}: ${best}`);
  }
});

test("a line of two kinds has the broken one on its own side", () => {
  const D = R.DOUBLE_OFFSET_M, at = (style) => drawn(new Drive().run(1, () => road([line(0, style)]), { v: 0 }).road.lines).strokes.map(([, , off, dashed]) => [Math.round((off + W / 2) * 100) / 100, dashed]);
  assert.deepEqual(at("solidDashed"), [[-D, false], [D, true]]);
  assert.deepEqual(at("dashedSolid"), [[-D, true], [D, false]]);
  assert.deepEqual(at("doubleSolid"), [[-D, false], [D, false]]);
});

test("all dashes are alike: 3 m every 8 m from behind the car to the end, flowing with the distance driven, never jumping", () => {
  const d = new Drive(), msg = () => road(CITY);
  let last = null, v = d.run(1, msg, { v: 13 });
  const check = (speed, frames) => {
    for (let i = 0; i < frames; i++) {
      const before = d.road.ego.s;
      v = d.frame(msg, { v: speed });
      const { dash } = drawn(v.road.lines), inner = dash.filter(([a, b]) => a > R.LINE_NEAR_M + 0.01 && b < M.SCENE_FAR_M - 0.01);
      assert.ok(inner.every(([a, b, w]) => near(b - a, 3, 1e-6) && w === 1));
      for (let k = 1; k < inner.length; k++) assert.ok(near(inner[k][0] - inner[k - 1][0], 8, 1e-6));
      assert.ok(dash[0][0] < -8 && dash[dash.length - 1][1] > 84);
      const phase = ((inner[0][0] % 8) + 8) % 8, moved = d.road.ego.s - before;
      if (last !== null) assert.ok(near(((((last - phase) % 8) + 12) % 8) - 4, moved, 1e-6), "moved as far as the car, a message or not");
      last = phase;
    }
  };
  check(13, 90); check(7, 60); check(0, 60);
  const still = drawn(v.road.lines).dash;
  assert.deepEqual(drawn(d.run(1, msg, { v: 0 }).road.lines).dash, still, "standing still they stand still");
  // the model's own lines, without messages, have the same dashes in the same places
  const own = M.laneSpans("dashed", v.travel);
  for (const [a, b] of own.slice(1, -1)) assert.ok(still.some(([p, q]) => near(a, p, 1e-6) && near(b, q, 1e-6)), `${a}`);
});

test("no line is drawn where the message leaves the road open", () => {
  const d = new Drive(), msg = (s) => road(CITY, { open: [40 - s, 46 - s, 60 - s, 63 - s] });
  d.run(1, msg, { v: 10 });
  for (let i = 0; i < 90; i++) {
    const { solid, dash } = drawn(d.frame(msg, { v: 10 }).road.lines);
    assert.equal(solid.length, 3);
    for (const [a, b] of [...solid, ...dash]) for (const [p, q] of [[40, 46], [60, 63]]) assert.ok(b <= p - d.s + 0.05 || a >= q - d.s - 0.05, `${a}-${b} over ${p - d.s}`);
    assert.ok(near(solid[0][1], 40 - d.s, 0.05) && near(solid[1][0], 46 - d.s, 0.05));
  }
  // one that is found late opens gently
  const e = new Drive(), part = (v) => drawn(v.road.lines).solid.find(([a]) => near(a, 20, 0.3))?.[2];
  assert.equal(part(e.run(1.5, () => road(CITY), { v: 0 })), undefined);
  const w = part(e.run(0.2, () => road(CITY, { open: [20, 25] }), { v: 0 }));
  assert.ok(w > 0 && w < 1, `${w}`);
  assert.equal(part(e.run(1, () => road(CITY, { open: [20, 25] }), { v: 0 })), undefined);
});

test("between messages the lines are carried by the car's motion, and a corrected middle is reached gently", () => {
  // drifting to the left while driving straight on a road that runs 0.05 rad to the right
  const d = new Drive(), msg = (s) => road(CITY, { center: straight(0.05 * s, (x) => 0.05 * x) });
  d.run(1.5, msg, { v: 10 });
  let last = null, worst = 0;
  for (let i = 0; i < 60; i++) {
    const y = d.frame(msg, { v: 10 }).road.lines.lateral(0, 10);
    if (last !== null) worst = Math.max(worst, Math.abs(y - last - 0.5 / 60));
    last = y;
  }
  assert.ok(worst < 0.004, `off by ${worst}`);
  const e = new Drive(), y = [];
  e.run(1.5, () => road(CITY), { v: 0 });
  for (let i = 0; i < 60; i++) y.push(e.frame(() => road(CITY, { center: straight(0.6) }), { v: 0 }).road.lines.lateral(0, 10) + W / 2);
  const steps = y.slice(1).map((v, i) => v - y[i]);
  assert.ok(Math.min(...steps) >= 0 && Math.max(...steps) < 0.08, `no jump: ${Math.max(...steps)}`);
  assert.ok(near(y[59], 0.6, 0.01));
});

test("changing lanes: every line stays where it is on the screen, only counted from the next lane", () => {
  for (const dir of [1, -1]) {
    // the car glides one lane over; past the middle the message counts from the new lane
    const d = new Drive(), at = (s) => Math.min(1, Math.max(0, (s - 20) / 30)) * W * dir, flip = (s) => (Math.abs(at(s)) > W / 2 ? dir : 0);
    const msg = (s) => road(CITY.map((l) => ({ ...l, place: l.place - flip(s) })), { center: straight(flip(s) * W - at(s)) });
    const drift = (s) => Math.abs(at(s));
    const places = (v) => { const l = v.road.lines; return l.tracks.map((o) => [`${o.looks[o.looks.length - 1].style} ${o.looks[o.looks.length - 1].color}`, l.lateral(o.place, 10), o.alpha, o.looks.length]); };
    let last = places(d.run(1.5, msg, { v: 10 })), flips = 0, was = 0;
    for (let i = 0; i < 60 * 5; i++) {
      const v = d.frame(msg, { v: 10 }), now = places(v), own = v.road.lines.tracks.find((o) => o.looks[0].color === "yellow").place;
      if (own !== was && i) flips++;
      was = own;
      assert.equal(now.length, CITY.length);
      now.forEach(([kind, y, alpha, looks], k) => {
        assert.equal(kind, last[k][0]);
        assert.ok(Math.abs(y - last[k][1]) < 0.12, `${kind} jumped ${y - last[k][1]} at ${drift(d.s)}`);
        assert.deepEqual([alpha, looks], [1, 1], "nothing blinks");
      });
      last = now;
    }
    assert.equal(flips, 1);
    assert.equal(was, -1 - dir);
    assert.ok(near(last[2][1], (-1.5 - dir) * W, 0.02), "one lane further from the yellow lines");
  }
});

test("the paint at a place is that of its line: two for a double one, the place itself where there is none", () => {
  const at = (lines, place) => new Drive().run(1, () => road(lines), { v: 0 }).road.lines.paint(place).map(([off, w]) => [Math.round(off * 100) / 100, Math.round(w * 100) / 100]);
  assert.deepEqual(at([line(0, "dashed"), line(1, "solid")], 0), [[-1.7, 1]]);
  assert.deepEqual(at([line(0, "doubleSolid", "yellow"), line(1, "solid")], 0).sort((a, b) => a[0] - b[0]), [[-1.85, 1], [-1.55, 1]]);
  assert.deepEqual(at([line(0, "solid")], 1), [[1.7, 1]]);
});

test("a line that comes, goes or changes its kind does it in about 0.3 s", () => {
  const d = new Drive(), more = [...CITY, line(4, "solid")];
  d.run(1.5, () => road(CITY), { v: 0 });
  const alpha = (v) => v.road.lines.tracks.find((o) => o.place === 4)?.alpha;
  const steps = (msg, frames) => Array.from({ length: frames }, () => { const v = d.frame(msg, { v: 0 }); return alpha(v) ?? 0; });
  const up = steps(() => road(more), 40), down = steps(() => road(CITY), 40);
  for (const list of [up, down]) for (let i = 1; i < list.length; i++) assert.ok(Math.abs(list[i] - list[i - 1]) < 0.07, "no blink");
  assert.deepEqual([up[39], down[39]], [1, 0]);
  // half shown by the message: half drawn
  assert.ok(near(d.run(1, () => road(CITY.map((l) => ({ ...l, alpha: 0.5 }))), { v: 0 }).road.lines.tracks[0].alpha, 0.5));
  // dashed to solid: where both have paint it never gets fainter
  d.run(1, () => road(CITY), { v: 0 });
  const solid = () => road(CITY.map((l) => (l.place === 1 ? line(1, "solid") : l))), off = Math.round(W / 2 * 100) / 100;
  let both = 0;
  for (let i = 0; i < 40; i++) {
    const mine = drawn(d.frame(solid, { v: 0 }).road.lines).strokes.filter((k) => k[2] === off);
    const clear = 1 - mine.reduce((left, [, a]) => left * (1 - a), 1);
    assert.ok(clear > 0.95, `${clear}`);
    if (mine.length === 2) both++;
  }
  assert.ok(both > 6 && both < 24, `${both} frames`);
  assert.deepEqual(drawn(d.frame(solid, { v: 0 }).road.lines).strokes.filter((k) => k[2] === off), [["white", 1, off, false]]);
});

test("where the road ends there is a soft band outside its last line; where that is not known the road dissolves", () => {
  const strips = (lines) => {
    const seen = [], r = Object.create(PrettyRenderer.prototype), l = new Drive().run(1.5, () => road(lines), { v: 0 }).road.lines;
    r.layout = M.prettyLayout(1280, 720); r.lctx = { beginPath() {}, fill() { seen[seen.length - 1].push(this.globalAlpha); } };
    l.trace = (ctx, vp, from, to, d0, d1) => { seen.push([Math.min(d0, d1), Math.max(d0, d1)]); };
    l.between = (ctx, vp, d0, d1) => { seen.push([Math.min(d0(9), d1(9)), Math.max(d0(9), d1(9))]); };
    r.drawRoadSurface(l, "", 0.5, 1); const surface = seen.splice(0); r.drawRoadEdges(l, "", 0.42); delete l.trace; delete l.between;
    return { surface, bands: seen };
  };
  const edge = (p) => (p - 0.5) * W, both = strips(CITY);
  assert.equal(both.surface.length, 1);
  assert.ok(near(both.surface[0][0], edge(-3) - M.EDGE_OUT_M) && near(both.surface[0][1], edge(3) + M.EDGE_OUT_M));
  assert.ok(both.bands.length > 4 && both.bands.every(([a, b]) => b < edge(-3) + 0.5 || a > edge(3) - 0.5));
  assert.ok(both.bands.some(([a, b]) => (a + b) / 2 > edge(3) + 0.3) && both.bands.some(([a, b]) => (a + b) / 2 < edge(-3) - 0.3));
  const open = strips(CITY.map((l) => (l.place === 3 ? { ...l, edge: false } : l)));
  assert.ok(open.bands.every(([, b]) => b < 0), "no band on the right");
  assert.ok(open.surface.length > 3 && open.surface.slice(1).every(([a, , alpha]) => near(a, edge(3)) && alpha < 0.5));
});

/** The road's ends as the message has them, at each point of the middle: metres from it and how much is drawn. */
const kerbs = (left, right, la = () => 1, ra = () => 1) => { const at = Array.from({ length: 23 }, (_, i) => -10 + 5 * i); return { leftEdge: at.map(left), leftEdgeAlpha: at.map(la), rightEdge: at.map(right), rightEdgeAlpha: at.map(ra) }; };
test("where the road's ends come with the message the road reaches to them, and the band beside the last line is gone", () => {
  const d = new Drive(), side = (x) => Math.min(1, Math.abs(x - 40) / 10), l = d.run(1.5, () => road(CITY, kerbs(() => 13, (x) => 9 + 0.02 * (x + 10), undefined, side)), { v: 0 }).road.lines;
  const [left, right] = l.rims, at = (rim, name, x) => l.at(rim[name], x);
  assert.deepEqual([left.show, right.show, left.even, left.flat, right.flat], [1, 1, true, true, false]);
  assert.ok(near(at(left, "dist", 20), 13) && near(at(right, "dist", 20), 9.6, 0.02) && near(at(right, "dist", 95), 11.1, 0.03));
  assert.ok(near(at(right, "glow", 40), 0, 0.12) && near(at(right, "glow", 45), 0.5, 0.1) && near(at(right, "glow", 60), 1), "nothing where a side street opens, and no hard end");
  assert.ok(near(at(left, "out", 20), 13 + M.EDGE_OUT_M) && near(at(right, "shut", 40), 0, 0.12));
  // the last line's own band is not drawn as well
  const r = Object.create(PrettyRenderer.prototype), seen = [];
  r.layout = M.prettyLayout(1280, 720); r.edgeColor = [1, 2, 3, 1]; r.lctx = { beginPath() {}, fill() {}, createLinearGradient: () => ({ addColorStop() {} }) };
  l.trace = () => seen.push("line"); l.between = (_ctx, _vp, d0) => seen.push(Math.sign(d0(5)));
  r.drawRoadEdges(l, "", 0.42);
  assert.deepEqual([[...new Set(seen)], seen.length], [[-1, 1], 2 * M.EDGE_BANDS.length]);
});
test("the road's ends stay on the ground between messages, go over gently, keep their place in a lane change and leave slowly", () => {
  const d = new Drive(), wide = (s) => road(CITY, kerbs((x) => (x + s > 40 ? 16 : 12), () => 9)), at = (x) => d.road.lines.at(d.road.lines.rims[0].dist, x);
  d.run(1.5, wide, { v: 10 });
  let worst = 0;
  for (let i = 0, last = at(20); i < 60; i++) { d.frame(wide, { v: 10 }); worst = Math.max(worst, Math.abs(at(20) - last)); last = at(20); }
  assert.ok(worst < 0.5, `${worst} m from one frame to the next, over a step of 4 m`);
  const c = new Drive(); c.run(1, () => road(CITY, kerbs(() => 12, () => 9)), { v: 0 });
  c.run(0.12, () => road(CITY, kerbs(() => 13, () => 9)), { v: 0 }); const part = c.road.lines.at(c.road.lines.rims[0].dist, 20);
  assert.ok(part > 12.05 && part < 12.95, `${part}`);
  // into the lane on the right: the same road, counted from another middle
  const n = new Drive(); n.run(1, () => road(CITY, { center: straight(1.6), ...kerbs(() => 12, () => 9) }), { v: 0 });
  const edge = () => { const l = n.road.lines; return l.at(l.lat, 10) - l.at(l.rims[0].dist, 10); }, was = edge();
  for (let i = 0; i < 30; i++) { n.frame(() => road(CITY.map((o) => ({ ...o, place: o.place - 1 })), { center: straight(1.6 - 0 + W), ...kerbs(() => 12 + W, () => 9 - W) }), { v: 0 }); assert.ok(near(edge(), was, 0.02), `${edge()} ${was}`); }
  // nobody knows the end there: distance and strength are 0. It fades where it is, comes back where it is, and the road stays as wide
  const b = new Drive(), known = () => road(CITY, kerbs(() => 13, () => 9)), not = () => road(CITY, kerbs(() => 0, () => 9, () => 0)); b.run(1, known, { v: 0 });
  for (const msg of [not, known]) for (let i = 0; i < 40; i++) {
    const l = b.frame(msg, { v: 0 }).road.lines, rim = l.rims[0], j = 12;
    assert.ok(rim.glow[j] < 0.03 || near(rim.dist[j], 13, 0.05), `${rim.dist[j]} at ${rim.glow[j]}`);
    assert.ok(rim.out[j] > 3.5 * W - 0.01, "never inside the last line");
  }
  const half = new Drive().run(1, () => road(CITY, kerbs((x) => (x < 30 ? 13 : 0), () => 9, (x) => (x < 30 ? 1 : 0))), { v: 0 }).road.lines;
  assert.ok(near(half.at(half.rims[0].dist, 27), 13, 0.01) && near(half.at(half.rims[0].dist, 60), 13, 0.01), "no dive to the middle");
  // a line on the road's end or beyond it fades, and comes back once it is well within; our own lane's two stay whatever the end says
  const p = new Drive(), offs = (l) => [...new Set(l.strokes.filter((o) => o.alpha > 0.02).map((o) => Math.round((o.off / W + 0.5) * 2) / 2))].filter(Number.isInteger).sort((x, y) => x - y);
  const three = [line(-1, "dashed"), line(0, "solid"), line(1, "dashed"), line(2, "solid")], end = (m) => () => road(three, kerbs(() => m, () => 9));
  assert.deepEqual(offs(p.run(1, end(1.5 * W + 0.5), { v: 0 }).road.lines), [-1, 0, 1, 2]);
  let least = 1, before = null;
  for (let i = 0; i < 60; i++) {
    const l = p.frame(end(1.5 * W - 0.4), { v: 0 }).road.lines, now = l.tracks[0].alpha * (1 - l.tracks[0].past);
    if (before !== null) assert.ok(Math.abs(now - before) < 0.12, "without a jump"); before = now; least = Math.min(least, now);
  }
  assert.ok(least === 0); assert.deepEqual(offs(p.road.lines), [0, 1, 2]);
  assert.deepEqual(offs(p.run(1, end(1.5 * W + 0.3), { v: 0 }).road.lines), [0, 1, 2], "not yet"); assert.deepEqual(offs(p.run(1, end(1.5 * W + 0.6), { v: 0 }).road.lines), [-1, 0, 1, 2]);
  assert.deepEqual(offs(new Drive().run(1, end(0.3 * W), { v: 0 }).road.lines), [0, 1, 2]);
  // gone from the message, or not one for every point: as before, with the band at the last line
  n.run(0.1, () => road(CITY), { v: 0 }); assert.ok(n.road.lines.rims[0].show > 0 && n.road.lines.rims[0].show < 1);
  assert.deepEqual(n.run(0.5, () => road(CITY, { ...kerbs(() => 12, () => 9), leftEdge: [12, 12], rightEdgeAlpha: Array(23).fill(NaN) }), { v: 0 }).road.lines.rims.map((rim) => rim.show), [0, 0]);
});

// ---------- junctions ----------
/** A road 12 m wide that leaves ours at x to the right (dir 1) or left, from our kerb 9 m beside us and round corners of 4 m. */
const sideAt = (x, dir, over = {}) => {
  const kerb = (turn) => [[8, 0], [4.2, 0.8], [1.2, 3.8], [0, 8], [0, 14], [0, 26], [0, 40]].flatMap(([a, b]) => [x + turn * (6 + a), dir * (9 + b)]);
  return { id: dir > 0 ? 1 : 2, alpha: 1, near: kerb(-1), far: kerb(1), centerLine: false, inner: [x - 14, 0, x + 14, 0], ...over };
};
const shift = (side, s) => ({ ...side, ...Object.fromEntries(["near", "far", "inner"].map((k) => [k, side[k].map((v, i) => (i % 2 ? v : v - s))])) });
const nine = () => kerbs(() => 9, () => 9);
/** Our road with a junction at x (from where it starts), as the message has it s metres on. */
const cross = (x, over = {}) => (s) => ({ ...road(CITY, { center: straight(), ...nine() }), sides: [shift(sideAt(x, -1), s), shift(sideAt(x, 1), s)], leftOpen: [x - 14 - s, x + 14 - s], rightOpen: [x - 14 - s, x + 14 - s], ...over });
const pointsIn = (curve) => Array.from({ length: curve.m }, (_, k) => [curve.x[k], curve.y[k]]);

test("the roads that meet ours stay on the ground between messages, come and go softly, and a corrected one is reached gently", () => {
  const d = new Drive(); let v = d.run(1, cross(40), { v: 10 }); const last = d.s;
  for (let i = 0; i < 20; i++) {
    v = d.frame(null, { v: 10, send: false });
    const [left, right] = v.road.sides;
    assert.ok(near(left.at, 40 - d.s, 0.25) && near(right.far.x[right.far.m - 1], 46 - d.s, 0.25), `${left.at} after ${d.s - last} m`);
  }
  const turn = new Drive(), out = (o) => o.road.sides[0].middle.y[0]; turn.run(1, cross(40), { v: 0, yawRate: 0.2 });
  const before = out(turn.frame(null, { v: 0, yawRate: 0.2, send: false })), after = out(turn.run(0.2, null, { v: 0, yawRate: 0.2, send: false }));
  assert.ok(after - before > 0.5, `a left turn swings it to the right: ${after - before}`);
  const still = new Drive(); v = still.run(1, cross(40), { v: 0 }); still.frame(cross(42), { v: 0 });
  v = still.run(0.2, cross(42), { v: 0 }); assert.ok(v.road.sides[0].at > 40.8 && v.road.sides[0].at < 41.8, `${v.road.sides[0].at}`);
  v = still.run(1, cross(42), { v: 0 }); assert.ok(near(v.road.sides[0].at, 42, 0.02));
  // one more, then none: 0.3 s each way
  const fade = new Drive(); fade.run(1, () => road(CITY, nine()), { v: 0 }); assert.equal(fade.road && fade.frame(null, { v: 0 }).road.sides, null);
  let most = 0; for (let i = 0; i < 40; i++) { const w = fade.frame(cross(40), { v: 0 }).road.sides?.[0].alpha ?? 0; assert.ok(w - most < 0.09); most = Math.max(most, w); }
  assert.ok(most > 0.95);
  v = fade.run(1, () => road(CITY, nine()), { v: 0 }); assert.equal(v.road.sides, null);
});

test("a side road's kerbs are round at the corners, pass its points and fade over their last stretch; the yellow line begins beyond the corner", () => {
  const { road: r } = new Drive().run(1, () => ({ ...cross(40)(0), sides: [sideAt(40, 1, { centerLine: true, alpha: 0.6 })] }), { v: 0 }), [one] = r.sides, given = sideAt(40, 1);
  assert.ok(near(one.alpha, 0.6, 1e-3) && one.near.m === one.far.m);
  for (const [curve, list] of [[one.near, given.near], [one.far, given.far]]) for (let i = 0; i < list.length; i += 2) assert.ok(pointsIn(curve).some(([x, y]) => near(x, list[i], 1e-3) && near(y, list[i + 1], 1e-3)));
  for (let k = 1; k < one.near.m; k++) assert.ok(one.near.c[k] * one.near.c[k - 1] + one.near.s[k] * one.near.s[k - 1] > Math.cos(25 * Math.PI / 180), "no corner is sharp");
  assert.deepEqual([one.near.part[one.near.tail], one.near.part[one.near.m - 1]], [1, 0]);
  const out = []; one.near.beside(one.near.tail, 1, (x, y) => out.push(x, y)); assert.ok(out[0] < 34, "outside of the near kerb is before the road");
  one.far.beside(one.far.tail, 1, (x, y) => out.push(x, y)); assert.ok(out[2] > 46);
  assert.ok(near(one.line, 1) && near(one.middle.x[0], 40, 1e-3) && near(one.middle.y[0], 23, 1e-3) && near(one.middle.y[one.middle.m - 1], 49, 1e-3));
});

test("a side road that cannot be drawn is left out, the others are not", () => {
  const good = sideAt(40, 1), bad = [{ near: good.near.slice(2) }, { near: [], far: [] }, { near: Array(60).fill(1), far: Array(60).fill(1) }, { near: null }];
  const sides = [...bad.map((o, i) => ({ ...good, ...o, id: 10 + i })), good], v = new Drive().run(1, () => ({ ...cross(40)(0), sides }), { v: 0 });
  assert.deepEqual(v.road.sides.map((s) => Math.round(s.at)), [40]);
  assert.equal(new Drive().run(1, () => ({ ...cross(40)(0), sides: Array.from({ length: 12 }, (_, i) => ({ ...good, id: i })) }), { v: 0 }).road.sides.length, 8);
  assert.ok(new Drive().run(1, () => ({ ...cross(40)(0), sides: "?", leftOpen: [3], rightOpen: null }), { v: 0 }).road.lines.whole);
});

test("where a road leaves ours its kerb is cut off exactly there, for good at 1000, and the cut moves with the ground", () => {
  const d = new Drive(), msg = (s) => ({ ...cross(40)(s), rightOpen: [26 - s, 1000] }), l = d.run(1, msg, { v: 0 }).road.lines, [left, right] = l.rims;
  assert.deepEqual([l.whole, left.whole, right.whole], [false, false, false]);
  const cut = (rim) => spans(rim.runs, rim.cuts).map((r) => r.map((v) => Math.round(v * 100) / 100));
  assert.deepEqual(cut(left).map(([a, b, w]) => [Math.max(a, -10), Math.min(b, 100), w]), [[-10, 26, 1], [54, 100, 1]]);
  assert.deepEqual(cut(right).map(([, b, w]) => [b, w]), [[26, 1]]);
  for (let i = 0; i < 30; i++) { const now = d.frame(msg, { v: 8 }).road.lines.rims[0]; assert.ok(near(cut(now)[0][1], 26 - d.s, 0.3), `${cut(now)[0][1]} at ${d.s}`); }
  // an opening that gets much longer is still the same one: nothing of the old kerb comes back on the way
  const wider = (s) => ({ ...cross(40)(s), rightOpen: [14 - s, 1000] }), go = new Drive(); go.run(1, msg, { v: 0 });
  for (let i = 0; i < 40; i++) { const now = cut(go.frame(wider, { v: 0 }).road.lines.rims[1]); assert.ok(now.length === 1 && now[0][2] === 1 && now[0][1] <= 26.01 && now[0][1] >= 13.99, JSON.stringify(now)); }
});

test("a side road's kerbs begin where ours end, also when the two were measured half a metre apart; softly where ours is not known", () => {
  const off = (dy) => ["near", "far"].reduce((o, k) => ({ ...o, [k]: o[k].map((v, i) => (i % 2 ? v + dy : v)) }), sideAt(40, 1)), msg = (over = {}) => () => ({ ...cross(40)(0), sides: [off(0.5)], leftOpen: [], ...over });
  const { lines, sides: [one] } = new Drive().run(1.5, msg(), { v: 0 }).road, [, right] = lines.rims;
  assert.ok(near(one.near.y[0], 9, 0.02) && near(one.far.y[0], 9, 0.02) && near(one.near.x[0], 26, 0.05) && near(one.far.x[0], 54, 0.05), `${one.near.y[0]}`);
  assert.ok(near(one.near.c[0], 1, 1e-6) && near(one.far.c[0], -1, 1e-6), "on in our kerb's own direction");
  assert.ok(near(one.near.met, 1, 1e-3) && near(one.near.y[one.near.tail], 9.5 + 26, 1e-3), "further out it is where the message has it");
  const ours = [], theirs = []; lines.pass(20, 26, (u, y, s, c, i, f) => { ours[0] = y + c * (right.dist[i - 1] * (1 - f) + right.dist[i] * f + 1); }); one.near.beside(0, 1, (_, y) => theirs.push(y));
  assert.ok(near(ours[0], theirs[0], 0.02), "the bands meet too");
  const dark = new Drive().run(1.5, msg(kerbs(() => 9, () => 9, undefined, () => 0)), { v: 0 }).road.sides[0]; assert.ok(dark.near.met < 0.01);
  const far = new Drive().run(1.5, msg({ sides: [off(5)] }), { v: 0 }).road.sides[0]; assert.ok(near(far.near.y[0], 14, 1e-3), "another place altogether is left alone");
  const end = new Drive().run(1.5, msg({ sides: [off(0.4)], rightOpen: [26, 1000], roadEnd: 54 }), { v: 0 }).road, { crossKerb } = end.lines, bar = crossKerb.call(end.lines);
  assert.ok(near(end.sides[0].far.x[0], bar.x[1], 0.02) && near(end.sides[0].far.y[0], bar.y[1], 0.02) && end.sides[0].far.met > 0.99, "at the end of ours the far one goes on from the kerb across it");
  assert.equal(new Drive().run(1, () => ({ sides: [sideAt(12, 1)] }), { v: 0 }).road.sides[0].near.met, 0, "without our road");
});

test("where our road ends there is one kerb across it and nothing beyond; the band of our way goes over the last six metres", () => {
  const v = new Drive().run(1.5, () => ({ ...cross(40)(0), roadEnd: 46 }), { v: 0 }), l = v.road.lines, bar = l.crossKerb();
  assert.ok(near(l.end.x, 46, 0.01) && near(l.end.w, 1, 1e-3));
  assert.ok(pointsIn(bar).every(([x]) => near(x, 46, 0.05)) && near(bar.y[0], -9, 0.05) && near(bar.y[bar.m - 1], 9, 0.05));
  const out = []; bar.beside(0, 1, (x) => out.push(x)); assert.ok(near(out[0], 47, 0.05), "its band lies beyond");
  const { solid, dash } = drawn(l); assert.ok([...solid, ...dash].every(([, to, w]) => to < 46.05 || w < 0.01));
  assert.ok(spans(l.runs, l.cuts).every(([, to, w]) => to < 46.05 || w < 0.01), "nor any ground");
  assert.deepEqual([30, 40, 43, 46, 60].map((x) => Math.round(pathLeft(l.end, x) * 100) / 100), [1, 1, 0.5, 0, 0]);
  assert.equal(pathLeft(null, 60), 1);
});

test("while we turn there is no middle: the roads are drawn all the same, and at the end of ours a kerb joins the two", () => {
  const only = (sides, roadEnd) => () => ({ sides, roadEnd }), d = new Drive(), both = [sideAt(12, -1), sideAt(12, 1)];
  let v = d.run(1, only(both, -1), { v: 0 });
  assert.equal(v.road.lines, null); assert.equal(v.road.sides.length, 2); assert.deepEqual([...v.road.sides[0].inner], [-2, 0, 26, 0]);
  assert.ok(v.road.quiet < 0.05, "the model's own edges make way");
  const { curve, alpha } = v.road.wall; assert.ok(near(alpha, 1, 1e-3));
  assert.deepEqual(pointsIn(curve).map(([x, y]) => [Math.round(x), Math.round(y)]).sort((a, b) => a[1] - b[1]), [[26, -9], [26, 9]]);
  const out = []; curve.beside(0, 1, (x) => out.push(x)); assert.ok(out[0] > 26, "its band lies on the far side");
  assert.equal(new Drive().run(1, only(both, 0), { v: 0 }).road.wall, null, "a crossing goes on");
  assert.equal(new Drive().run(1, only([both[0]], 20), { v: 0 }).road.wall, null, "one alone joins nothing");
  assert.ok(sceneLog(v).length > 200);
  v = d.run(1, () => ({}), { v: 0 }); assert.equal(v.road, null);
});

test("a junction is drawn on one ground, and without one the drawing is the same as ever", () => {
  const none = () => ({ marks: crosswalk(20), ...road(CITY, nine()) }), draw = (msg) => sceneLog(new Drive().run(2, msg, { v: 0 }));
  draw(none);
  assert.deepEqual(draw(() => ({ ...none(), sides: [], leftOpen: [], rightOpen: [], roadEnd: 0 })), draw(none));
  for (const dark of [true, false]) {
    const look = M.palette(dark).scene, log = sceneLog(new Drive().run(2, (s) => ({ ...cross(40)(s), sides: [sideAt(40, -1, { centerLine: true }), sideAt(40, 1)], roadEnd: 46 }), { v: 0 }), dark);
    const fills = log.filter((l) => l.startsWith("fill ")).map((l) => JSON.parse(l.slice(l.indexOf("[")))), full = M.css([...look.road.slice(0, 3), 1]);
    assert.ok(fills.filter(([, color]) => color === full).length >= 3, "our ground and theirs, opaque on a picture of their own");
    assert.ok(log.some((l) => l.startsWith("drawImage")), "laid under the bands once");
    assert.ok(fills.some(([a, color]) => color === M.css([...look.line.yellow.slice(0, 3), 1]) && near(a, look.line.yellow[3], 0.01)));
  }
});

test("at a crosswalk there may be no lines: the road stays as it was; only without a middle the model's is drawn", () => {
  const d = new Drive(); d.run(1.5, () => road(CITY), { v: 0 });
  const l = d.run(3, () => ({ ...road([]), marks: crosswalk(8) }), { v: 0 }).road.lines;
  assert.deepEqual([l.show, l.tracks.length, l.strokes.length, l.left, l.right], [1, 0, 0, -3, 3]);
  assert.equal(new Drive().run(1, () => road([]), { v: 0 }).road.lines.show, 1);
  const one = new Drive().run(1, () => road(CITY.filter((o) => o.place !== 0)), { v: 0 }).road.lines;
  assert.deepEqual([one.show, one.tracks.some((o) => o.place === 0)], [1, false], "a line that is not known is not drawn");
});

test("a picture older than 0.7 s, the same one again, or one from before it, says nothing", () => {
  const play = (stamp, seconds = 2) => {      // stamp(t): the message's picture and when the comma made it, s by the comma's clock
    const d = new Drive(); let v = null;
    for (let i = 0; i < seconds * 60; i++) v = d.frame(() => { const [eof, made] = stamp(d.t - 40); return { ...road(CITY), timestampEof: eof * 1e9, madeAt: made * 1e9 }; }, { v: 0 });
    return v.road;
  };
  assert.equal(play((t) => [t - 0.15, t]).lines.show, 1);
  assert.equal(play((t) => [t - 0.8, t]), null, "it was old when it was sent");
  assert.equal(play((t) => [t + 1, t]), null, "from another run of the comma");
  assert.equal(play((t) => [Math.min(t, 60.5), t]), null, "the Jetson hangs: the same picture over and over");
  assert.equal(play((t) => [t - 0.15, t], 1).lines.show, 1);
  const st = new LiveState(), m = (eof, valid = true) => ({ valid, timestampEof: eof * 1e9 });
  st.onRoadMarks(m(10), 1); st.onRoadMarks(m(10), 2); st.onRoadMarks(m(9.8), 3); assert.equal(st.rx.roadMarks, 1);
  st.onRoadMarks(m(10, false), 4); assert.equal(st.rm.valid, false); st.onRoadMarks(m(10), 5); assert.equal(st.rm.valid, false);
  st.onRoadMarks(m(10.2), 6); st.onRoadMarks(m(3), 7); assert.equal(st.rx.roadMarks, 6, "one that came late");
  st.onRoadMarks(m(3.1), 7.1); st.onRoadMarks(m(3.2), 7.2); assert.equal(st.rx.roadMarks, 7.2, "a comma that started again");
});

test("what cannot be drawn or is far too much of it is left out", () => {
  const ring = (n) => Array.from({ length: n }, (_, i) => [10 + Math.cos(i / n * 6.283), Math.sin(i / n * 6.283)]).flat(), mark = (id, xy, alpha = 1) => ({ id, kind: "symbol", color: "white", alpha, xy });
  const v = new Drive().run(1, () => ({ ...road(CITY), open: [10, 5, 10], marks: [mark(1, ring(400)), mark(2, ring(401))],
    posts: [{ id: 1, x: 5, y: 99, height: 0.8, alpha: 1 }, { id: 2, x: 999, y: 2, height: 0.8, alpha: 1 }, { id: 3, x: 5, y: 2, height: 1000, alpha: 1 }, { id: 4, x: 5, y: 2, height: 0.8, alpha: 1 }] }), { v: 0 }).road;
  assert.deepEqual([v.marks.map((m) => m.pts.length), v.posts.length, v.lines.tracks.length, v.lines.openings.list.length], [[800], 1, 7, 0]);
  const many = new Drive().run(1, () => ({ marks: Array.from({ length: 30 }, (_, i) => mark(i, ring(390))) }), { v: 0 }).road.marks;
  assert.equal(many.length, Math.floor(6000 / 390), "all of them together have a limit");
  assert.equal(new Drive().run(1, () => ({ ...road(CITY), speed: 200 }), { v: 0 }).road, null);
});

test("without a middle in the message the model's lines are drawn, and one takes over from the other without a gap", () => {
  const d = new Drive();
  assert.equal(d.run(1, () => ({ ...road([]), center: [] }), { v: 0 }).road, null);
  assert.equal(d.run(1, () => ({ ...road(CITY), center: [0, 0] }), { v: 0 }).road, null, "lines without a middle are none");
  assert.equal(d.run(1, () => ({ ...road(CITY), laneWidth: 0 }), { v: 0 }).road, null);
  const none = () => ({ ...road([]), center: [] });
  for (const msg of [() => road(CITY), none]) {
    for (let i = 0; i < 60; i++) {
      const lines = d.frame(msg, { v: 0 }).road?.lines, show = lines ? lines.show : 0;
      assert.ok(R.comes(show) >= 1 || R.leaves(show) >= 1);
    }
  }
  assert.equal(d.run(0.5, none, { v: 0 }).road, null);
});

test("cars and the blind spot follow the lines that are drawn", () => {
  const d = new Drive(), bend = (x) => 0.003 * x * x, v = d.run(1.5, () => road(CITY, { center: straight(0, bend) }), { v: 0 });
  const l = v.road.lines, cars = [{ forward: 20, heading: 0 }];
  d.road.update(prettyInput(d.st, d.t, [2, 2, 2, 2], 0, d.memo).road, { ...v, cars }, d.t);
  assert.ok(near(cars[0].heading, M.sceneHeading(0.006 * 22), 0.03), `${cars[0].heading}`);
  const zone = M.bsmZone({ cx: 0, horizon: 0, focal: 1, camH: 1 }, [{ points: l.beside(1) }], 1).find((s) => near(s.f, 10));
  assert.ok(near(zone.l[0] * M.sceneDepth(10), l.lateral(1, 10), 0.02));
});

test("while the camera sees a red light there is no green one, whatever the plan or the navigation say", () => {
  const d = new Drive(), lit = (v) => v.road?.signal?.lit.map(Math.round);
  assert.deepEqual(lit(d.run(1, null, { v: 0, plan: { traffic: 1, observed: 1 } })), [1, 0, 0]);
  for (let i = 0; i < 180; i++) assert.deepEqual(lit(d.frame(null, { v: 0, plan: { traffic: 2, observed: 1 } })), [1, 0, 0]);
  const light = new R.SignalLight(), navi = { lamp: "green", seconds: 9, distance: 30 };
  light.update({ traffic: 1, observed: 1, navi, stopX: 20, modelStop: null }, 10, 0, 0);
  let t = 10, out = null;
  for (let i = 0; i < 60; i++) out = light.update({ traffic: 2, observed: 1, navi, stopX: 20, modelStop: null }, t += 1 / 60, 1 / 60, 0);
  assert.deepEqual([out.lit, out.secondsShow], [[1, 0, 0], 0], "red, without the green one's seconds");
  for (let i = 0; i < 60; i++) out = light.update({ traffic: 2, observed: 0, navi, stopX: 20, modelStop: null }, t += 1 / 60, 1 / 60, 0);
  assert.equal(out.lit[2], 1);
});

test("the light: red while the plan stops for one, green for two seconds after a red, never on an open road", () => {
  const d = new Drive();
  assert.equal(d.run(3, null, { plan: { traffic: 2 } }).road, null, "trafficState 2 alone only means the model goes on");
  let v = d.run(1, () => ({ marks: [{ id: 1, kind: "stopLine", color: "white", alpha: 1, xy: rect(40, 40.4, -3, 3) }] }), { v: 0, plan: { traffic: 1 } });
  assert.deepEqual([v.road.signal.show, v.road.signal.lit.map(Math.round)], [1, [1, 0, 0]]);
  assert.ok(near(v.road.signal.forward, 40.2, 0.6), `over the stop line: ${v.road.signal.forward}`);
  const seen = { green: 0 };
  for (let i = 0; i < 60 * 4; i++) { v = d.frame(null, { v: 0, plan: { traffic: 2, observed: 2 }, send: false }); if (v.road?.signal && v.road.signal.lit[2] > 0.5) seen.green += 1 / 60; }
  assert.ok(seen.green > 1.7 && seen.green < 2.5, `${seen.green.toFixed(2)} s`);
  assert.equal(v.road, null);
  // released without a green ahead: it goes out
  d.run(1, null, { v: 0, plan: { traffic: 1 } });
  assert.equal(d.run(1.5, null, { v: 0, plan: { traffic: 0 } }).road, null);
});

test("a red light that is over goes out; green is shown only where it was seen, by the camera or by the navigation", () => {
  const seen = (steps) => {      // steps: [seconds, state]; what was lit in each of them
    const light = new R.SignalLight(); let t = 10; light.update({ traffic: 0, observed: 0, navi: null, stopX: 20, modelStop: null }, t, 0, 0);
    return steps.map(([seconds, state]) => { let red = 0, green = 0; for (let i = 0; i < seconds * 60; i++) { const out = light.update({ traffic: 2, observed: 0, navi: null, stopX: 20, modelStop: null, ...state }, t += 1 / 60, 1 / 60, 0); if (out?.lit[0] > 0.5) red++; if (out?.lit[2] > 0.5) green++; } return [red > 0, green > 0]; });
  };
  const RED = { lamp: "red", seconds: 9, distance: 40 }, GREEN = { ...RED, lamp: "green" }, off = [false, false], red = [true, false];
  assert.deepEqual(seen([[1, { navi: RED }], [1, {}], [4, {}]]), [red, red, off], "the navigation fell silent: nobody saw green");
  assert.deepEqual(seen([[1, { traffic: 1 }], [1, {}], [4, {}]]), [red, red, off], "the plan goes on: nobody saw green");
  assert.deepEqual(seen([[1, { navi: RED }], [1, { navi: GREEN }]])[1][1], true);
  assert.deepEqual(seen([[1, { traffic: 1 }], [1, { observed: 2 }]])[1][1], true);
  assert.deepEqual(seen([[3, { observed: 2 }], [3, { navi: GREEN }]]), [off, off], "there was no red one before");
  // the same through the whole view: at a stop the navigation tells of a red light 40 m on, once
  const d = new Drive(), navi = { connected: true, publishMonoTimeNanos: 1e9, trafficSignal: { visible: true, present: true, receivedMonoTimeNanos: 1e9, redValid: true, redOn: true, redRemainSec: 9, distanceM: 40 } }, lit = [0, 0, 0];
  d.run(0.2, null, { v: 0, plan: { traffic: 2 } }); d.st.onCarrotNavi(navi, d.t);
  for (let i = 0; i < 300; i++) (d.frame(null, { v: 0, plan: { traffic: 2 } }).road?.signal?.lit || []).forEach((v, k) => { lit[k] = Math.max(lit[k], v); });
  assert.deepEqual(lit, [1, 0, 0]);
});

test("a comma that started again counts from the beginning: its lights are later than those of before", () => {
  const light = new R.SignalLight(), show = (seconds, from, made, observed, traffic = 2) => { let s; for (let i = 0; i < seconds * 60; i++) s = light.update({ traffic, observed, planAt: from + i / 60, planMade: made + i / 60, navi: null, stopX: 20, modelStop: null }, from + i / 60, 1 / 60, 0); return s?.lit; };
  assert.deepEqual(show(1, 100, 5000, 1, 1), [1, 0, 0]); show(1, 130, 20, 1, 1);
  assert.deepEqual(show(1, 131, 21, 2), [0, 0, 1]);
});

test("a plan or a roadMarks message that the comma itself calls invalid says nothing", () => {
  const flip = (b64) => { const raw = Buffer.from(b64, "base64"); raw[26] ^= 1; return raw.toString("base64"); };      // Event.valid: bit 80 of its data, kept the other way round
  for (const [service, b64] of [["roadMarks", ROAD_MARKS_BASE64], ["longitudinalPlan", PLAN_BASE64]]) {
    const decode = (text) => globalThis.CarrotRawCapnp.decodeReplayEvent(bytes(text), service);
    assert.deepEqual([decode(b64).valid, decode(flip(b64)).valid], [true, false], service);
    assert.ok(receive([[service, b64]])[service]); assert.equal(receive([[service, flip(b64)]])[service] ?? null, null, service);
  }
});

test("a line that changes back and forth has two looks at most, and none of them comes or goes in one go", () => {
  // seen(k): how much one sees of it, under what lies over it
  const lines = new R.RoadLines(), o = { looks: [] }, seen = (k) => { const last = o.looks.length - 1; let left = 1, sum = 0; for (let i = last; i >= 0; i--) { const a = i < last ? o.looks[i].w * R.leaves(o.looks[last].w) : last ? R.comes(o.looks[i].w) : 1; if (o.looks[i].style === k) sum += left * a; left *= 1 - a; } return sum; };
  const kinds = ["dashed", "solid", "doubleSolid"]; let was = null, most = 0, step = 0;
  for (let i = 0; i < 1200; i++) {
    lines.look(o, kinds[Math.floor(i / 6) % (i < 600 ? 2 : 3)], "white");
    const now = o.looks[o.looks.length - 1]; now.w = Math.min(1, now.w + 1 / 18); if (now.w >= 1) o.looks = [now];
    const list = kinds.map(seen); if (was) step = Math.max(step, ...list.map((v, k) => Math.abs(v - was[k]))); was = list; most = Math.max(most, o.looks.length);
  }
  assert.ok(most <= 2, `${most} looks at once`); assert.ok(step < 0.12, `${step} in one frame`);
  for (let i = 0; i < 30; i++) { lines.look(o, "solid", "yellow"); o.looks.at(-1).w = Math.min(1, o.looks.at(-1).w + 1 / 18); }
  assert.deepEqual([o.looks.at(-1).style, o.looks.at(-1).color], ["solid", "yellow"], "what is told in the end is what it looks like");
});

test("the light hangs where the model stops, or 30 m ahead, never so near that it leaves the picture", () => {
  const light = new R.SignalLight(), at = (state) => { let s; for (let i = 0; i < 300; i++) s = light.update({ traffic: 1, observed: 0, navi: null, stopX: null, modelStop: null, ...state }, i / 60, 1 / 60, 0); return s.forward; };
  assert.ok(near(at({}), R.SIGNAL_DEFAULT_M, 0.1));
  assert.ok(near(at({ modelStop: 48 }), 48, 0.5));
  assert.ok(near(at({ modelStop: 48, stopX: 36 }), 36, 0.5));
  assert.ok(near(at({ stopX: 4 }), R.SIGNAL_MIN_M, 0.5));
});

test("the navigation's seconds stand beside the lamp they belong to", () => {
  const light = new R.SignalLight(), base = { observed: 0, stopX: null, modelStop: null };
  let s;
  for (let i = 0; i < 60; i++) s = light.update({ ...base, traffic: 1, navi: { lamp: "red", seconds: 12, distance: 40 } }, i / 60, 1 / 60, 0);
  assert.deepEqual([s.seconds, s.secondsShow], [12, 1]);
  for (let i = 60; i < 120; i++) s = light.update({ ...base, traffic: 1, navi: { lamp: "left", seconds: 5, distance: 40 } }, i / 60, 1 / 60, 0);
  assert.equal(s.secondsShow, 0, "the left arrow's seconds are not the red's");
  for (let i = 120; i < 180; i++) s = light.update({ ...base, traffic: 1, navi: { lamp: "red", seconds: 7, distance: 400 } }, i / 60, 1 / 60, 0);
  assert.equal(s.secondsShow, 0, "nor are those of a light farther on");
});

test("the lane strip: only when both numbers are known, sliding over when they change", () => {
  const d = new Drive(), at = (laneCount, laneIndex) => () => ({ laneCount, laneIndex });
  for (const [count, index] of [[0, 0], [4, 0], [0, 2], [3, 4], [40, 2]]) assert.equal(new Drive().run(1, at(count, index), { v: 0 }).road, null, `${index}/${count}`);
  let v = d.run(1, at(4, 2), { v: 0 });
  assert.deepEqual([v.road.strip.show, v.road.strip.count, v.road.strip.index, v.road.strip.now], [1, 4, 2, { count: 4, index: 2 }]);
  let t = 0;
  while (d.frame(at(4, 3), { v: 0 }).road.strip.now.index !== 3 && t < 30) t++;
  v = d.run(0.1, at(4, 3), { v: 0 });
  assert.ok(v.road.strip.index > 2.2 && v.road.strip.index < 2.95 && v.road.strip.mix > 0 && v.road.strip.mix < 1, `on its way: ${v.road.strip.index}`);
  v = d.run(0.9, at(4, 3), { v: 0 });
  assert.deepEqual([v.road.strip.index, v.road.strip.old], [3, null]);
  v = d.run(0.15, at(0, 0), { v: 0 });
  assert.ok(v.road.strip.show < 1);
  assert.equal(d.run(0.5, at(0, 0), { v: 0 }).road, null);
  d.run(1, at(4, 2), { v: 0 });
  assert.equal(d.run(1.5, null, { v: 0 }).road, null, "and not from an old message");
});

test("the lane strip fits under our car on every shape of screen, clear of what the layout has there", () => {
  for (const [w, h] of [[1920, 480], [1600, 480], [2340, 1080], [1920, 1280], [1280, 720], [1024, 768], [800, 800], [375, 363], [390, 844], [1080, 2340]]) {
    for (const map of [false, true]) {
      const place = PrettyRenderer.prototype.lanePlace.call({ layout: M.prettyLayout(w, h, { map }) });
      assert.ok(place.y >= place.car + 4 * place.u, `${w}x${h}: below the car (${place.y} against ${place.car})`);
      assert.ok(place.y + place.h <= place.floor + 0.01, `${w}x${h}: above ${place.floor}`);
    }
  }
});

test("the lane strip's words exist in every language", () => {
  for (const lang of ["ko", "en", "zh"]) {
    const line = readFileSync(new URL(`../js/translations/${lang}.js`, import.meta.url), "utf8").match(/traverse_pretty_lane: "([^"]+)"/);
    assert.ok(line && line[1].includes("{lane}") && line[1].includes("{count}"), lang);
  }
});

test("posts are carried by the car's motion like the marks, and fade in and out", () => {
  const post = (s, over = {}) => ({ posts: [{ id: 5, x: 40 - s, y: 1.7, height: 0.8, alpha: 1, striped: true, ...over }] });
  const d = new Drive(), first = d.run(0.15, (s) => post(s), { v: 10 }).road.posts[0];
  assert.ok(first.alpha > 0 && first.alpha < 1);
  d.run(1, (s) => post(s), { v: 10 });
  let last = null, worst = 0;
  for (let i = 0; i < 60; i++) { const p = d.frame((s) => post(s), { v: 10 }).road.posts[0]; if (last !== null) worst = Math.max(worst, Math.abs(last - p.x - 10 / 60)); last = p.x; }
  assert.ok(worst < 0.02, `off by ${worst}`);
  assert.equal(d.run(1.2, null, { v: 0 }).road, null);
  const bad = new Drive().run(1, () => ({ posts: [{ id: 1, x: 500, y: 0, height: 1, alpha: 1 }, { id: 2, x: 5, y: 0, height: 0, alpha: 1 }] }), { v: 0 });
  assert.equal(bad.road, null);
});

test("cars, posts, the light and our car are drawn far to near", () => {
  const r = Object.create(PrettyRenderer.prototype), order = [];
  r.layout = M.prettyLayout(1280, 720);
  Object.assign(r, { drawCar: (c) => order.push(c.key), drawPost: (p) => order.push(p.id), drawTrafficLight: () => order.push("light"), drawEgoCar: () => order.push("ego") });
  const car = (key, forward, lateral) => ({ key, lateral, forward, depth: M.sceneDepth(forward) }), post = (id, x, y) => ({ id, x, y });
  r.drawCars({ cars: [car("far", 40, 0), car("left", 12, -3.5)], road: { signal: { forward: 30 },
    posts: [post("p50", 50, 1.7), post("p35", 35, 1.7), post("beside", 14, -1.75), post("outside", 13, -5.2), post("p8", 8, 1.7), post("behind", -4, 1.7)] } }, M.palette(true), null);
  assert.deepEqual(order, ["p50", "far", "p35", "light", "outside", "left", "beside", "p8", "ego", "behind"]);
});

test("forty posts are drawn from one picture each of the striped and the plain kind", () => {
  const { canvas, log } = recorder();
  let made = 0;
  const own = canvas.ownerDocument.createElement;
  canvas.ownerDocument.createElement = () => { made += 1; return own(); };
  const r = new PrettyRenderer(canvas, {});
  r.resize(1280, 720, 1);
  made = 0; log.length = 0;
  const posts = Array.from({ length: 40 }, (_, i) => ({ x: 50 - i, y: 1.7, height: 0.8, striped: i % 2 === 0, alpha: 1 }));
  for (const p of posts) r.drawPost(p, M.palette(true).scene.post);
  assert.equal(made, 2);
  assert.equal(log.filter((l) => l.startsWith("drawImage")).length, 40);
});

// ---------- what reaches the canvas ----------
function recorder() {
  const log = [];
  const make = () => {
    const state = { globalAlpha: 1, fillStyle: "", strokeStyle: "" };
    return new Proxy(state, {
      get(target, key) {
        if (key in target) return target[key];
        if (key === "measureText") return () => ({ width: 10 });
        if (/^create.*Gradient$/.test(String(key))) return (...args) => { const stops = []; return { stops, args, addColorStop: (at, c) => stops.push([Math.round(at * 1000) / 1000, c]) }; };
        return (...args) => { log.push([String(key), ...args.map((a) => (typeof a === "number" ? Math.round(a * 100) / 100 : typeof a)), key === "fill" ? JSON.stringify([Math.round(target.globalAlpha * 1000) / 1000, target.fillStyle?.stops?.[0]?.[1] ?? target.fillStyle]) : ""].join(" ")); };
      },
      set(target, key, value) { target[key] = value; return true; },
    });
  };
  const ctx = make(), layer = { width: 0, height: 0, getContext: () => make() };
  const canvas = { width: 0, height: 0, style: {}, ownerDocument: { createElement: () => layer }, getContext: () => ctx };
  return { canvas, log };
}
function sceneLog(view, dark = true) {
  const { canvas, log } = recorder();
  const r = new PrettyRenderer(canvas, {});
  r.sprites = null; r.resize(1280, 720, 1);
  log.length = 0;
  r.drawScene(view, M.palette(dark), null);
  if (view.road?.signal) r.drawTrafficLight(view.road.signal, M.palette(dark));
  return log;
}

test("without messages, with expired ones and with nothing to say the drawing is the same", () => {
  const draw = (d, msg, opt) => { const v = d.run(4, msg, { v: 0, ...opt }); return sceneLog(v); };
  // (nothing to say: no marks, no posts, no lines, lane numbers unknown)
  draw(new Drive(), null, {});           // (the headlamps' picture is made once)
  const never = draw(new Drive(), null, {}), empty = draw(new Drive(), () => ({}), {});
  const gone = new Drive();
  gone.run(2, () => ({ marks: crosswalk(30), laneCount: 4, laneIndex: 2, posts: [{ id: 1, x: 9, y: 1.7, height: 0.8, alpha: 1, striped: true }],
    ...road(CITY, { open: [28, 36] }) }), { v: 0 });
  const expired = draw(gone, null, {});
  assert.ok(never.length > 200);
  assert.deepEqual(empty, never);
  assert.deepEqual(expired, never);
});

test("yellow, blue and white lines, a crosswalk and the light all reach the canvas, in both themes", () => {
  const v = new Drive().run(2, () => ({ marks: crosswalk(30), ...road(CITY, { open: [29, 35] }) }), { v: 0, plan: { traffic: 1 } });
  for (const dark of [true, false]) {
    const log = sceneLog(v, dark), fills = log.filter((l) => l.startsWith("fill ")).join("\n"), look = M.palette(dark).scene;
    const rgb = (c) => c.slice(0, 3).join(",");
    for (const color of ["yellow", "blue", "white"]) assert.equal(fills.split(M.css(look.line[color])).length - 1, 1, `${color} lines in one fill`);
    assert.ok(fills.includes(M.css(look.mark.white)), "crosswalk");
    assert.ok(fills.includes(rgb(look.path)), "path");
    assert.ok(fills.includes(rgb(look.edge)), "the road's ends");
  }
});

test("the pretty mode's colors: grey clay cars, the path the only blue, no palette entry missing", () => {
  for (const dark of [true, false]) {
    const look = M.palette(dark).scene;
    for (const key of ["road", "edge", "line", "mark", "path", "pathFar", "car", "lead", "shadow", "post", "strip"]) assert.ok(look[key], `${dark} ${key}`);
    for (const [r, g, b] of [look.car, look.lead]) assert.ok(Math.max(r, g, b) - Math.min(r, g, b) <= 26, `clay ${r},${g},${b}`);
    const [r, , b] = look.path;
    assert.ok(b - r > 100);
  }
});

test("marks are drawn a little larger than they are, never smaller, whichever way their outline turns", () => {
  const vp = M.prettyLayout(1280, 720).scene, corners = rect(20, 24, 1, 1.5);
  const area = (p) => Math.abs(p.reduce((sum, [x, y], i) => { const [u, v] = p[(i + 1) % p.length]; return sum + x * v - u * y; }, 0)) / 2;
  const back = []; for (let i = corners.length - 2; i >= 0; i -= 2) back.push(corners[i], corners[i + 1]);
  const exact = area(Array.from({ length: 4 }, (_, i) => M.project(vp, corners[2 * i + 1], corners[2 * i])));
  for (const xy of [corners, back]) {
    const road = new Drive().run(1, () => ({ marks: [{ id: 1, kind: "crosswalk", color: "white", alpha: 1, xy }] }), { v: 0 }).road, seen = [];
    const r = Object.create(PrettyRenderer.prototype), put = (x, y) => seen.push([x, y]);
    r.layout = { scene: vp }; r.lctx = { beginPath() {}, moveTo: put, lineTo: put, closePath() {}, fill() {} };
    r.drawMarks(road.marks, () => "", M.palette(true));
    assert.ok(seen.length === 4 && area(seen) > exact * 1.05 && area(seen) < exact * 1.6, `${area(seen)} against ${exact}`);
  }
});

test("the soft band has its colour's full strength once, at its brightest strip, with or without the comma's lines", () => {
  for (const msg of [() => road(CITY), null]) {
    const v = new Drive().run(2, msg, { v: 0 });
    v.edges = [{ points: [[0, 8], [100, 8]], side: 1, opacity: 1 }];
    const look = M.palette(true).scene.edge, fills = sceneLog(v).filter((l) => l.startsWith("fill ")).map((l) => JSON.parse(l.slice(l.indexOf("["))));
    const strengths = fills.filter(([, color]) => color === M.css([...look.slice(0, 3), 1])).map(([a]) => a);
    assert.ok(strengths.length >= M.EDGE_BANDS.length);
    assert.ok(near(Math.max(...strengths), look[3], 0.03) && Math.min(...strengths) < 0.05, `${Math.min(...strengths)} to ${Math.max(...strengths)}`);
  }
});

test("our path lets what is painted on the road show through, a third as strong", () => {
  const v = new Drive().run(2, () => ({ marks: crosswalk(12), ...road(CITY) }), { v: 0 });
  const fills = sceneLog(v).filter((l) => l.startsWith("fill ")), mark = M.palette(true).scene.mark.white.slice(0, 3).join(",");
  const strength = fills.filter((l) => l.includes(mark) && l.includes("0.92")).map((l) => Number(JSON.parse(l.slice(l.indexOf("[")))[0]));
  assert.deepEqual(strength, [1, 0.33]);
  assert.ok(fills.findIndex((l) => l.includes(mark) && l.includes("[0.33,")) > fills.findIndex((l) => l.includes(M.palette(true).scene.path.slice(0, 3).join(","))));
});

test("the light stays in its place; the distance to the car ahead makes way for it", () => {
  const r = Object.create(PrettyRenderer.prototype), lead = { lead: true, lateral: 0, depth: M.carDepth(30, 0), opacity: 1, kind: "car" };
  r.layout = M.prettyLayout(1280, 720); r.p = { measure: () => 70 };
  const view = (signal) => ({ cars: [lead], lead: { forward: 30 }, road: signal ? { signal } : null });
  const alone = r.leadLabel(view(null)), box = M.carBox(r.layout.scene, 0, lead.depth);
  assert.ok(near(alone.x, box.cx) && alone.y < box.gy - box.h);
  const aside = r.leadLabel(view({ forward: 8, lateral: 0, show: 1 })), light = r.signalBox({ forward: 8, lateral: 0 });
  assert.ok(aside.x - 35 > box.cx + box.w / 2 && aside.y > light.cy + light.w * 0.185, "beside the car, under the light");
  const half = r.leadLabel(view({ forward: 8, lateral: 0, show: 0.5 }));
  assert.ok(half.x > alone.x && half.x < aside.x, "it slides over while the light comes in");
  const far = { lead: true, lateral: 0, depth: M.carDepth(60, 0), opacity: 1, kind: "car" }, timed = (more) => {
    const signal = { forward: 45, lateral: 0, show: 1, ...more };
    return r.leadLabel({ cars: [far], lead: { forward: 60 }, road: { signal } }).y - r.signalBox(signal).cy;
  };
  const clear = 25 * r.layout.scene.scale - 0.01;
  assert.ok(timed({ seconds: 12, secondsShow: 1 }) >= clear && timed({ seconds: 12, secondsShow: 0 }) < clear, "clear of the seconds beside it");
  assert.deepEqual(r.leadLabel(view({ forward: 8, lateral: 5, show: 1 })).x, alone.x, "a light elsewhere does not matter");
});

test("the headlamps light the road ahead on both sides, more with the high beam", () => {
  assert.ok(beamLight(2, 8, 1.5) > 0.15 && near(beamLight(2, 8, 1.5), beamLight(2, 8, -1.5)));
  assert.ok(beamLight(3, 20, 3) > beamLight(2, 20, 3) && beamLight(2, -3, 1) === 0 && beamLight(2, 60, 0) === 0);
});

test("the 3D view and the phone app never ask for the pretty mode's services", () => {
  const base = "../src/features/drive/contents/traverse_live/";
  for (const file of ["view.js", "scene.js"]) assert.doesNotMatch(readFileSync(new URL(base + file, import.meta.url), "utf8"), /roadMarks|pretty_marks|longitudinalPlan/);
});
