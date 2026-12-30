import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import * as M from "../src/features/drive/contents/traverse_live/pretty_model.js";
import { PrettyRenderer, networkNavi, prettyInput } from "../src/features/drive/contents/traverse_live/pretty_view.js";
import { CHEVRON_STEP_M, FFSD_CARD, FFSD_DARK, FFSD_LIGHT, ffsdLayout, ffsdPalette, pathChevrons } from "../src/features/drive/contents/traverse_live/ffsd_layout.js";
import { beamLight, lampLevels } from "../src/features/drive/contents/traverse_live/pretty_ego.js";
import { ASIDE, FFSD_SHAPE, FRONT_LIGHT, TAIL_LEVEL, aside, edgeLight, roadFade } from "../src/features/drive/contents/traverse_live/ffsd_look.js";
import { FFSD_WORDS, WayAhead, WayDone, ffsdFeeds, ffsdWords, routeTraffic, stateWord, timeParts, turnWord } from "../src/features/drive/contents/traverse_live/ffsd_data.js";
import { FfsdRenderer, createFfsdView, edgeInsets } from "../src/features/drive/contents/traverse_live/ffsd_view.js";
import { warnAt, warnLines } from "../src/features/drive/contents/traverse_live/ffsd_bsm.js";
import {
  TRAVERSE_FFSD_START_BUTTON_ID, TRAVERSE_LIVE_DECODER_URL, TRAVERSE_LIVE_MODES, TRAVERSE_PRETTY_START_BUTTON_ID, createTraverseLiveContent,
  installTraverseLiveLauncher,
} from "../src/features/drive/contents/traverse_live/content.js";
import { LiveState } from "../src/features/drive/contents/traverse_live/state.js";
import { RoadPaint } from "../src/features/drive/contents/traverse_live/pretty_marks.js";
import { FfsdMotion } from "../src/features/drive/contents/traverse_live/ffsd_motion.js";
import "../js/realtime/raw_capnp.js";

const near = (a, b, e = 1e-6) => Math.abs(a - b) <= e;
const file = (path) => readFileSync(new URL(path, import.meta.url), "utf8");
const words = (lang) => {
  let table = null;
  new Function("window", file(`../js/translations/${lang}.js`))({ CarrotTranslations: { register: (_name, pack) => { table = pack.strings; } } });
  return table;
};

// ---------- a canvas that keeps what is written on it ----------
/** Letters get about the width they have in the page's font (Hangul and Hanzi a whole em, the rest 0.58). */
const wide = (text, size) => [...String(text)].reduce((sum, c) => sum + (c.charCodeAt(0) > 0x2e80 ? 0.95 : 0.58) * size, 0);
function screen() {
  const texts = [], calls = [];
  const make = (main) => {
    const state = { globalAlpha: 1, fillStyle: "", strokeStyle: "", font: "10px x", letterSpacing: "0px" };
    const size = () => Number(/([\d.]+)px/.exec(state.font)[1]);
    return new Proxy(state, {
      get(target, key) {
        if (key in target) return target[key];
        if (key === "measureText") return (text) => ({ width: wide(text, size()) + String(text).length * (parseFloat(target.letterSpacing) || 0) });
        if (key === "getTransform") return () => ({ a: 1 });
        if (key === "getImageData") return (_x, _y, w, h) => ({ data: new Uint8ClampedArray(w * h * 4) });
        if (/^create.*Gradient$/.test(String(key))) return () => ({ addColorStop() {} });
        return (...args) => { if (main) { calls.push(String(key)); if (key === "fillText") texts.push(args[0]); } };
      },
      set(target, key, value) { target[key] = value; return true; },
    });
  };
  const layers = () => { const ctx = make(false); return { width: 0, height: 0, getContext: () => ctx }; };
  const ctx = make(true), canvas = { width: 0, height: 0, style: {}, ownerDocument: { createElement: layers }, getContext: () => ctx };
  return { canvas, texts, calls };
}
const XS = Array.from({ length: 33 }, (_, i) => 192 * (i / 32) ** 2), line = (y) => ({ x: XS, y: XS.map(() => y) });
/** What HLV mode's motion (or pretty mode's smoother) gives for a straight road with a car ahead, with roadMarks (a Jetson) or without. */
function roadView({ marks = true, alert = null, v = 15, pretty = false } = {}) {
  const st = new LiveState(), smoother = new M.PrettySmoother(), paint = new RoadPaint(), motion = pretty ? null : new FfsdMotion();
  let view = null;
  for (let i = 0; i <= 60; i++) {
    const t = 50 + i * 0.05;
    st.onCarState({ vEgo: v, vEgoCluster: v, gearShifter: "drive", pcmCruiseGap: 2, vCruiseCluster: 60, cruiseState: { enabled: true } }, t);
    st.onCarControl({ latActive: true, longActive: true }, t);
    st.onSelfdrive({ enabled: true, ...(alert ? { alertText1: alert, alertText2: "", alertStatus: 1, alertSize: 1 } : {}) }, t);
    st.onModel({ laneLines: [-5, -1.7, 1.7, 5].map(line), laneLineProbs: [0.9, 0.9, 0.9, 0.9], roadEdges: [line(-8), line(8)], position: line(0) }, t);
    st.onRadar({ leadOne: { status: true, dRel: 30, vRel: 0, vLead: v, yRel: 0, radar: true } }, t);
    if (marks) st.onRoadMarks({ valid: true, timestampEof: t * 1e9, speed: v, yawRate: 0, marks: [], posts: [], laneCount: 4, laneIndex: 2, laneWidth: 3.4,
      center: [0, 0, 50, 0, 100, 0], open: [], lines: [-1, 0, 1, 2, 3].map((place) => ({ place, style: "dashed", color: "white", alpha: 1, edge: false })) }, t);
    st.advance(t);
    const input = prettyInput(st, t, [2, 2, 2, 1], 0, {}, null);
    if (motion) view = motion.update(input, st, t, [2, 2, 2, 1]); else { view = smoother.update(input, t); view.road = paint.update(input.road, view, t); }
  }
  return view;
}
// ---------- a car in the blind spot ----------
/** What the road's layer has at one point of the screen after `draw`: every shape filled over it, blended as a canvas does. */
function pixel(Renderer, view, pal, forward, lateral) {
  let at = null;
  const colour = (style, x, y) => {
    const read = (text) => { const [r, g, b, a = 1] = /^rgba?\(/.test(text) ? text.slice(text.indexOf("(") + 1, -1).split(",").map(Number) : [0, 0, 0]; return [r, g, b, a]; };
    if (typeof style === "string") return read(style);
    if (!style?.line) return [0, 0, 0, 0];
    const [x0, y0, x1, y1] = style.line, u = ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0)) / ((x1 - x0) ** 2 + (y1 - y0) ** 2 || 1), stops = style.stops.map(([t, c]) => [t, read(c)]);
    let k = 0; while (k < stops.length - 1 && stops[k + 1][0] <= u) k++;
    const [t0, a] = stops[k], [t1, b] = stops[Math.min(k + 1, stops.length - 1)], f = t1 > t0 ? Math.max(0, Math.min(1, (u - t0) / (t1 - t0))) : 0;
    return a.map((v, i) => v + (b[i] - v) * f);
  };
  const inside = (shape) => shape.reduce((n, p) => {
    for (let i = 0; i < p.length; i++) { const [ax, ay] = p[i], [bx, by] = p[(i + 1) % p.length]; if ((ay > at[1]) !== (by > at[1]) && at[0] < (bx - ax) * (at[1] - ay) / (by - ay) + ax) n += by > ay ? 1 : -1; }
    return n;
  }, 0) !== 0;
  const layer = () => {                    // each canvas has its own
    let sum = [0, 0, 0, 0], shape = [];
    const own = { sum: () => sum, beginPath: () => { shape = []; }, moveTo: (x, y) => shape.push([[x, y]]), lineTo: (x, y) => shape.at(-1).push([x, y]), clearRect: () => { sum = [0, 0, 0, 0]; },
      fillRect: (x, y, w, h) => { shape = [[[x, y], [x + w, y], [x + w, y + h], [x, y + h]]]; own.fill(); },
      fill: () => {
        if (!at || !inside(shape)) return;
        const [r, g, b, a0] = colour(state.fillStyle, ...at), a = a0 * state.globalAlpha, how = state.globalCompositeOperation, src = [r * a, g * a, b * a, a];
        if (how === "destination-out") sum = sum.map((v) => v * (1 - a)); else if (how === "lighter") sum = sum.map((v, i) => v + src[i]);
        else if (how === "destination-over") sum = sum.map((v, i) => v + src[i] * (1 - sum[3])); else sum = sum.map((v, i) => src[i] + v * (1 - a));
      },
      createLinearGradient: (...line) => { const stops = []; return { line, stops, addColorStop: (t, c) => stops.push([t, c]) }; }, createRadialGradient: () => ({ addColorStop() {} }), measureText: () => ({ width: 10 }) };
    const state = { globalAlpha: 1, globalCompositeOperation: "source-over", fillStyle: "" };
    const ctx = new Proxy(state, { get: (o, key) => (key in o ? o[key] : own[key] || (() => {})), set: (o, key, value) => { o[key] = value; return true; } });
    return { width: 0, height: 0, getContext: () => ctx };
  };
  const { canvas } = screen();
  canvas.ownerDocument = { createElement: layer };
  const r = new Renderer(canvas, {}); r.sprites = null; r.resize(1280, 720, 1);
  at = M.project(r.layout.scene, lateral, forward); r.drawScene({ ...view, pathOpacity: 0 }, pal, null);
  return r.lctx.sum().map((v) => Math.round(v * 1000) / 1000);
}
// ---------- how the road is painted ----------
test("the road is painted as measured on the photographs: dashes, widths, how far and how far aside; pretty mode keeps its own", () => {
  assert.deepEqual([M.SHAPE.dash.length, M.SHAPE.dash.period, M.SHAPE.width.solid, M.SHAPE.width.dashed, M.SHAPE.least], [3, 8, M.LINE_WIDTH_M, M.LINE_WIDTH_M, 1]);
  assert.ok(!M.SHAPE.turn && M.SHAPE.path === M.PATH_HALF_WIDTH_M && M.SHAPE.aside === null);
  for (const shape of Object.values(FFSD_SHAPE)) {
    assert.deepEqual([shape.dash.length, shape.dash.period, shape.width.solid, shape.width.dashed, shape.least], [4, 6.4, 0.12, 0.19, 0.8]);
    const first = M.laneSpans("dashed", 0, 0, shape.dash)[1][0];
    for (const travel of [0, 2.5, 13]) for (const [i, [from, to]] of M.laneSpans("dashed", travel, 0, shape.dash).entries()) {
      const turns = (from + travel - first) / 6.4;
      if (i && to < M.SCENE_FAR_M - 0.01) assert.ok(near(to - from, 4) && near(turns, Math.round(turns)), "they come nearer as far as we have driven");
    }
  }
  assert.ok(roadFade(0) === 1 && roadFade(40) === 1 && roadFade(80) < 0.7 && near(roadFade(M.SCENE_FAR_M), 0));
  assert.deepEqual([0, ASIDE[0], -ASIDE[1], 40].map(aside), [1, 1, 0.5, 0.5]);
  // at night a faint glow from the kerb outward, by day an even band with an end
  const night = edgeLight(true), day = edgeLight(false);
  assert.ok(night(0) === 0 && night(0.12) === 1 && night(0.5) < 0.7 && near(night(0.9), 0) && day(0) === 1 && day(0.6) === 1 && near(day(0.76), 0));
  // the lines of both roads on the comma's own data have that width; the ground at night is as good as black, by day the road is the lightest
  const sum = (c) => c[0] + c[1] + c[2], { scene } = FFSD_DARK;
  for (let i = 0; i < 3; i++) assert.ok(Math.abs(scene.road[i] - FFSD_DARK.bg1[i]) <= 3);
  assert.ok(sum(FFSD_LIGHT.scene.road) > sum(FFSD_LIGHT.bg1) && sum(FFSD_LIGHT.bg1) > sum(FFSD_LIGHT.scene.edge));
  assert.deepEqual([scene.line.white, scene.line.yellow, scene.path, scene.pathFar].map((c) => c.slice(0, 3)), [[214, 202, 186], [224, 164, 22], [18, 150, 255], [8, 118, 250]]);
});

test("HLV paints its own shapes on the road and gives the paint back to pretty mode as it was", () => {
  const view = roadView(), pal = FFSD_DARK, lines = view.road.lines, at = (Renderer, p, off) => pixel(Renderer, view, p, 3, off)[3];
  const { canvas } = screen(), r = new FfsdRenderer(canvas, {}); r.resize(1170, 540, 1); r.draw(view, frame(), pal);
  assert.equal(lines.shape, FFSD_SHAPE.dark); r.draw(view, frame(), FFSD_LIGHT); assert.equal(lines.shape, FFSD_SHAPE.light);
  assert.equal(new PrettyRenderer(canvas, {}).shape, M.SHAPE); assert.ok(at(FfsdRenderer, pal, 0) >= 0);
});

test("the headlamps light the road as in pretty mode, the high beam further; the lamps in front come on in steps and the tail lamps are plain to see", () => {
  assert.equal(FfsdRenderer.prototype.drawBeam, PrettyRenderer.prototype.drawBeam);
  for (const [x, y] of [[8, 1.8], [16, 3.5]]) assert.ok(beamLight(3, x, y) > beamLight(2, x, y) + 0.04, `${x}`);
  assert.ok(beamLight(2, 8, 1.8) > 0.15); assert.equal(beamLight(2, 30, 3), 0); assert.ok(beamLight(3, 30, 3) > 0);
  assert.deepEqual(FRONT_LIGHT[0], [0, 0, 0]); assert.equal(FRONT_LIGHT.length, 4);
  for (let i = 1; i < 4; i++) assert.ok(FRONT_LIGHT[i].reduce((a, b) => a + b) > FRONT_LIGHT[i - 1].reduce((a, b) => a + b));
  for (const model of ["traverse", "bolt", "elantra"]) {
    const state = { model, lamps: 1, brake: false }, tail = lampLevels(state, null, TAIL_LEVEL[model]);
    assert.ok(tail.tail > lampLevels(state).tail && tail.tail < 1); assert.equal(lampLevels({ ...state, brake: true }, null, TAIL_LEVEL[model]).left, 1);
  }
});

test("a car in the blind spot does not colour the ground of its lane, only the line between it and us", () => {
  for (const marks of [true, false]) for (const [i, side] of [[0, -1], [1, 1]]) for (const pal of [FFSD_DARK, FFSD_LIGHT]) {
    const off = roadView({ marks }), on = { ...off, bsm: [0, 1].map((k) => (k === i ? 1 : 0)) }, where = `marks ${marks}, side ${side}`;
    for (const forward of [-3, 0, 2, 6, 11]) for (const beside of [2.6, 3.4, 4.4]) {      // all across that lane, 1.7 to 5.1 m beside us
      assert.deepEqual(pixel(FfsdRenderer, on, pal, forward, side * beside), pixel(FfsdRenderer, off, pal, forward, side * beside), `${where}: ${forward} m ahead, ${beside} m beside`);
    }
    for (const forward of [-1, 0, 1]) {
      const [r, g, b, a] = pixel(FfsdRenderer, on, pal, forward, side * 1.7);
      assert.ok(a > 0.99 && [r, g, b].every((v, k) => near(v, pal.red[k], 1)), `${where}: the line at ${forward} m is ${[r, g, b, a]}`);
    }
    assert.deepEqual(pixel(FfsdRenderer, on, pal, 16, side * 1.7), pixel(FfsdRenderer, off, pal, 16, side * 1.7), "nothing further ahead");
    assert.deepEqual(pixel(FfsdRenderer, on, pal, 0, -side * 1.7), pixel(FfsdRenderer, off, pal, 0, -side * 1.7), "nor on the other side");
  }
  // pretty mode keeps its red lane
  const off = roadView({ pretty: true }), pal = M.palette(true), [r0] = pixel(PrettyRenderer, off, pal, 0, 3.4), [r1] = pixel(PrettyRenderer, { ...off, bsm: [0, 1] }, pal, 0, 3.4);
  assert.ok(r1 > 2 * r0, `${r0} to ${r1}`);
});

test("the warning comes and goes along the line and with the car, whole across a dashed one's gaps, on the model's line where the comma tells none, not where nothing warns", () => {
  assert.deepEqual([-13, -6, 0, 1, 14, 30].map(warnAt), [0, 1, 1, 1, 0, 0]); assert.ok(near(warnAt(-9.5), 0.5, 1e-9) && near(warnAt(7.5), 0.5, 1e-9));
  const told = roadView(), plain = roadView({ marks: false });
  assert.deepEqual(warnLines([0, 0], told.road.lines, 1), []); assert.deepEqual(warnLines(null, told.road.lines, 1), []);
  for (const { road: { lines } } of [told, plain]) {
    const [one, ...more] = warnLines([0.4, 0], lines, 1); assert.ok(near(one.off, -1.7, 0.02) && near(one.strength, 0.4, 1e-6) && !more.length);
    const [right] = warnLines([0, 1], lines, 0.5); assert.ok(near(right.off, 1.7, 0.02) && near(right.strength, 0.5, 1e-6));
  }
  // the 3D road has no red ground left either and takes the same lines
  const road3d = file("../src/features/drive/contents/traverse_live/ffsd_road3d.js");
  assert.doesNotMatch(road3d, /uWarn|BSM_ALPHA|bsmSides/); assert.match(road3d, /warnLines\(view\.bsm, lines, w\)/);
});

const guidance = (over = {}) => ({ source: "carrotman", mainText: "Example Road", turnInfo: 1, turnDistance: 420, goalTime: 900, goalDistance: 12300, ...over });
const frame = (over = {}) => ({ speedKph: 54, gear: "D", limitKph: 60, cruiseOn: true, cruiseKph: 60, gap: 2, longActive: true, latActive: true, live: true,
  ego: { model: "traverse", lamps: 2, hazard: false }, guidance: guidance(), trip: null, clock: "12:58", nowMs: 0, music: null, map: null, outsideC: 12, fuelPct: 70,
  bsmCars: [], traffic: null, done: 0.4, route: null, laneText: (a, b) => `${a} / ${b}`, ...over });
const SONG = { title: "Example Song", artist: "Example Singer", playing: true, progress: 0.4, art: null };
const TRIP = { distance: 18400, duration: 1640, moving: 1500, avgKph: 44, autoRatio: 83, auto: 15272 };
const SCREENS = [[1170, 540], [844, 390], [932, 430], [667, 375], [780, 360], [880, 800], [800, 880], [1024, 768], [1280, 800], [1920, 1080], [1920, 480], [2340, 1080],
  [390, 844], [360, 740], [375, 667], [430, 932], [768, 1024], [320, 568], [420, 260], [360, 240], [600, 340], [520, 480], [375, 363], [260, 200], [700, 420]];

// ---------- the layout ----------
test("nothing covers anything else on any screen: speed, turn, map, clock, cards, our car, the lane strip", () => {
  const view = roadView(), languages = ["ko", "en", "zh"].map((lang) => { const table = words(lang); return [table, ffsdWords({ getUIText: (key) => table[key] })]; });
  const hit = (a, b) => a.x + a.w > b.x + 0.5 && b.x + b.w > a.x + 0.5 && a.y + a.h > b.y + 0.5 && b.y + b.h > a.y + 0.5;
  const long = { speedKph: 188, limitKph: 110, cruiseKph: 155, outsideC: -12.5, fuelPct: 100, ego: { model: "traverse", lamps: 3, hazard: true },
    guidance: guidance({ turnInfo: 5, turnDistance: 12300, mainText: "아주 긴 이름의 고속도로 분기점 방면 출구", goalTime: 41000, goalDistance: 456700 }) };
  for (const [w, h] of SCREENS) for (const [table, say] of languages) for (const values of [{}, long]) for (const held of [false, true]) {
    const { canvas } = screen(), r = new FfsdRenderer(canvas, {});
    r.insets = held ? (w > h ? { left: 47, right: 47, bottom: 21 } : { top: 47, bottom: 34 }) : {};
    r.resize(w, h, 1);
    for (const extra of [{ guidance: null }, {}, { music: SONG }, { guidance: null, trip: TRIP, music: SONG }]) {
      r.draw(view, frame({ map: { width: 640, height: 640 }, laneText: (a, b) => table.traverse_pretty_lane.replace("{lane}", a).replace("{count}", b), ...values, ...extra, say }), FFSD_DARK);
      const L = r.layout, vp = L.scene, k = vp.focal / M.EGO_DEPTH, wheels = vp.horizon + k * vp.camH;
      const boxes = { ...r.boxes, ourCar: { x: vp.cx - 1.05 * k, y: wheels - 1.8 * k, w: 2.1 * k, h: 1.8 * k } }, names = Object.keys(boxes).filter((name) => boxes[name]);
      const what = `${w}x${h}${held ? " with a notch" : ""} ${say("arrival")} ${values === long ? "long" : ""} ${Object.keys(extra)}`;
      for (const need of ["gears", "speed", "state", "clock", "strip"]) assert.ok(boxes[need], `${what}: ${need}`);
      for (const [i, name] of names.entries()) {
        const a = boxes[name];
        assert.ok(a.x > -0.5 && a.y > -0.5 && a.x + a.w < L.W + 0.5 && a.y + a.h < L.H + 0.5, `${what}: ${name} leaves the screen`);
        for (const other of names.slice(i + 1)) assert.ok(!hit(a, boxes[other]), `${what}: ${name} and ${other}`);
      }
    }
  }
});

test("the layout is the one agreed on: the road fills the screen, our car is a tenth of its height wide, two cards side by side", () => {
  // the camera stands about 10 m up and 16 m behind us and looks down 23 degrees, as in the photographs; the horizon is high up
  const land = ffsdLayout(1170, 540, { cards: 2 }), k = land.scene.focal / M.EGO_DEPTH;
  assert.deepEqual([land.kind, land.W, land.H, land.scene.x, land.scene.y, land.scene.w, land.scene.h], ["land", 1170, 540, 0, 0, 1170, 540]);
  assert.ok(near(land.scene.horizon / 540, 0.18) && land.scene.cx === 585 && near((land.scene.horizon + k * land.scene.camH) / 540, 0.64));
  assert.ok(2 * k / 540 > 0.09 && 2 * k / 540 < 0.105, `${2 * k / 540}`);
  assert.deepEqual([land.scene.lens.eye, land.scene.lens.back, Math.round(land.scene.lens.tilt * 180 / Math.PI)], [10, 16, 23]);
  assert.ok(near(2 * Math.atan(270 / land.scene.lens.focal) * 180 / Math.PI, 65, 1.5), 'about 65 degrees high');
  assert.ok(land.cards[0].y === land.cards[1].y && near(land.cards[1].x - land.cards[0].x - land.cards[0].w, FFSD_CARD.gap));
  assert.ok(near(land.cards[0].x + land.cards[1].x + land.cards[1].w, 1170) && land.cards[0].h === 84);
  assert.ok(near(land.map.w / 1170, 0.26) && near(land.map.h / 540, 0.55));
  const port = ffsdLayout(390, 844, { cards: 2 });
  assert.ok(port.kind === "port" && port.cards[0].x === port.cards[1].x && port.cards[1].y > port.cards[0].y && near(port.map.w / 390, 0.42));
  assert.ok(near(port.scene.horizon / port.H, 0.28));
  assert.ok(near(ffsdLayout(880, 800).map.w, ffsdLayout(880, 800).W * 0.3), "a foldable's inner screen keeps the wide layout with a larger map");
  const small = ffsdLayout(420, 260, { cards: 2 });
  assert.ok(small.kind === "small" && !small.cards.length && !small.map, "a slot of the page: the speed, the state and the next turn only");
});

test("the road stays where it is when a card or a song comes or goes, and words are never smaller than on a phone", () => {
  for (const [w, h] of SCREENS) {
    const scenes = [0, 1, 2].map((cards) => ffsdLayout(w, h, { cards }).scene);
    for (const key of ["horizon", "focal", "cx", "camH"]) assert.ok(scenes.every((s) => s[key] === scenes[0][key]), `${w}x${h} ${key}`);
    assert.ok(ffsdLayout(w, h).scale >= 0.72, `${w}x${h}: ${ffsdLayout(w, h).scale}`);
  }
});

test("what the device keeps free is counted only at the edges the view touches", () => {
  const at = (rect) => edgeInsets({ innerWidth: 844, innerHeight: 390, getComputedStyle: () => ({ paddingTop: "0px", paddingLeft: "47px", paddingRight: "47px", paddingBottom: "21px" }) }, { getBoundingClientRect: () => rect }, {});
  assert.deepEqual(at({ left: 0, top: 0, right: 844, bottom: 390 }), { top: 0, left: 47, right: 47, bottom: 21 });
  assert.deepEqual(at({ left: 100, top: 60, right: 500, bottom: 300 }), { top: 0, left: 0, right: 0, bottom: 0 });
  assert.ok(ffsdLayout(844, 390, { insets: { left: 47, right: 47, bottom: 21 } }).left * ffsdLayout(844, 390, {}).scale >= 47);
});

// ---------- without data ----------
const drawn = (view, data, size = [1170, 540], pal = FFSD_DARK) => {
  const { canvas, texts } = screen(), r = new FfsdRenderer(canvas, {});
  r.resize(...size, 1); r.draw(view, data, pal);
  return { r, texts };
};
// ---------- what makes way for something else ----------
const apart = (a, b) => a[2] <= b[0] || a[0] >= b[2] || a[3] <= b[1] || a[1] >= b[3];
test("the distance to the car ahead makes way for the light to the side where no other car is, else it stays over its car", () => {
  const r = Object.create(FfsdRenderer.prototype), size = 24, car = (lateral, more = {}) => ({ lead: false, key: `c${lateral}`, lateral, depth: M.carDepth(30, 0), opacity: 1, kind: "car", ...more }), lead = car(0, { lead: true });
  r.layout = ffsdLayout(932, 430, { cards: 2 }); r.p = { measure: () => 70 }; r.boxes = r.before = {};
  const u = r.layout.ui || 1, view = (others, now, signal = { forward: 8, lateral: 0, show: 1 }) => ({ cars: [lead, ...others], lead: { forward: 30 }, road: signal ? { signal } : null, now });
  const at = (others, now) => { const l = r.leadLabel(view(others, now)); return [l.x - 35, l.y - size * u / 2, l.x + 35, l.y + size * u / 2]; };
  const box = (c) => { const b = r.carSpot(c); return [b.x - b.w / 2, b.ground - b.h, b.x + b.w / 2, b.ground]; }, own = box(lead), spot = r.carSpot(lead), right = car(3.4), left = car(-3.4);
  const fresh = (others) => { r.leadLabel(view([], NaN, null)); return at(others); };
  assert.ok(fresh([])[0] > own[2], "on the right as in pretty mode");
  const aside = fresh([right]); assert.ok(aside[2] < own[0] && apart(aside, box(right)), "not over the car on the right");
  assert.ok(fresh([left])[0] > own[2]);
  const over = r.leadLabel(view([], NaN, null)), held = r.leadLabel(view([left, right])); assert.deepEqual([held.x, held.y], [over.x, over.y], "no room beside it");
  r.before = { speed: { x: 0, y: 0, w: spot.x - spot.w / 2, h: r.layout.H } }; const words = fresh([right]); assert.ok(near((words[0] + words[2]) / 2, spot.x, 0.01), "nor over what is written there"); r.before = {};
  // it goes over to the other side in a moment, not from one picture to the next
  fresh([]); let last = at([], 10), step = 0, i = 1; for (; i <= 60; i++) { const now = at([right], 10 + i / 60); step = Math.max(step, Math.abs(now[0] - last[0])); last = now; if (now[2] < own[0]) break; }
  assert.ok(i > 12 && i < 45 && step < 0.12 * (own[2] - own[0] + 180), `${i} pictures, ${step} px`);
});

test("how much faster the car beside us goes fades away as it came, in its place, and never from one picture to the next", () => {
  for (const Renderer of [FfsdRenderer, PrettyRenderer]) {
    const r = Object.create(Renderer.prototype); let log = []; r.layout = Renderer === FfsdRenderer ? ffsdLayout(932, 430, { cards: 2 }) : M.prettyLayout(1280, 720);
    r.ctx = { globalAlpha: 1 }; r.p = { measure: () => 70, pill() {}, text: (text, x, y) => log.push([text, r.ctx.globalAlpha, x, y]) };
    const car = { key: "b", lateral: 3.4, depth: M.carDepth(12, 0), opacity: 1, kind: "car" }, one = { key: "b", side: 1, kph: 12, forward: 12, lateral: 3.4 }, pal = { bsm: [1, 2, 3] };
    const draw = (now, list, cars = [car]) => { log = []; r.drawBsmLabels({ cars, now }, { bsmCars: list }, pal); return log[0] || ["", 0]; };
    assert.equal(draw(5, [])[1], 0);
    const came = [], went = []; let place = null;
    for (let i = 1; i <= 40; i++) { const l = draw(5 + i / 60, [one]); came.push(l[1]); place = l; }
    for (let i = 1; i <= 40; i++) { const l = draw(5 + (40 + i) / 60, [], i < 5 ? [car] : []); went.push(l[1]); if (l[1]) assert.deepEqual([l[0], l[2], l[3]], ["+12 km/h", place[2], place[3]]); }
    const steps = [0, ...came, ...went].map((v, i, all) => (i ? Math.abs(v - all[i - 1]) : 0)), lasts = (list) => list.filter((v) => v > 0.004 && v < 0.996).length / 60;
    assert.ok(near(came.at(-1), 1, 1e-6) && went.at(-1) === 0 && Math.max(...steps) < 0.1, `${Math.max(...steps)}`);
    assert.ok(Math.abs(lasts(came) - lasts(went)) < 0.04 && lasts(went) > 0.3, `came in ${lasts(came)} s, went in ${lasts(went)} s`);
  }
});

test("the time and the temperature are written beside the page's buttons while those are there, and come back once they have gone", () => {
  const view = roadView(), px = 176, STEP = 1 / 60;
  for (const [w, h] of SCREENS) {
    const r = new FfsdRenderer(screen().canvas, {}), what = `${w}x${h}`; let said = []; r.insets = {}; r.resize(w, h, 1);
    const { text } = r.p; r.p.text = (...all) => { if (all[0] === "12:58" || all[0] === "12.0°C") said.push([all[0], (w - r.layout.W * r.layout.scale) / 2 + all[1] * r.layout.scale, all[8] ?? 1, all[3]]); return text.apply(r.p, all); };
    const draw = (corner, now) => { r.corner = corner; said = []; r.draw({ ...view, now }, frame({ map: { width: 640, height: 640 } }), FFSD_DARK); return said; };
    const rest = draw(0, 100), sizes = rest.map((o) => o[3]), under = (list) => Math.max(0, ...list.filter((o) => o[1] > w - px).map((o) => o[2])); assert.ok(rest.length && under(rest) === 1, what);
    let i = 1, was = 1; for (; i <= 30; i++) { const now = under(draw(px, 100 + i * STEP)); assert.ok(was - now < 0.3 && (i < 5 || now < 0.01), `${what}: ${now} of it under the buttons after ${i} pictures`); was = now; }
    assert.ok(said.every(([, x, alpha]) => near(alpha, 1, 1e-6) && x <= w - px && x > w - px - 130), `${what}: ${said}`); if (w >= 844) assert.deepEqual(said.map((o) => o[3]), sizes, `${what}: room for both`);
    const { clock } = r.boxes, edges = (a) => [a.x, a.y, a.x + a.w, a.y + a.h];
    if (said.length) for (const [name, a] of Object.entries(r.boxes)) if (a && name !== "clock") assert.ok(apart(edges(a), edges(clock)), `${what}: ${name}`);
    for (; i <= 41; i++) assert.equal(under(draw(0, 100 + i * STEP)), 0, `${what}: they are still fading`);
    for (; i <= 70; i++) draw(0, 100 + i * STEP);
    assert.deepEqual(said, rest, `${what}: back again`);
  }
});

test("a car without a Jetson (no roadMarks) still has the road, the way and the cars, only without the lane numbers", () => {
  const without = roadView({ marks: false }), { r, texts } = drawn(without, frame());
  assert.equal(r.boxes.strip, undefined);
  assert.ok(without.road.lines.tracks.length === 4 && without.road.lines.show === 1 && without.pathOpacity > 0.9, "the model's lanes and the way");
  assert.ok(texts.includes("30.0") || texts.some((t) => /^30\.0/.test(t)), "how far the car in front is");
});

test("each thing that is not there leaves its place empty: a turn, a song, a map, a way, a trip", () => {
  const view = roadView(), all = drawn(view, frame({ music: SONG, map: { width: 640, height: 640 } })).r.boxes;
  assert.ok(all.turn && all.map && all.music && all.drive);
  const none = drawn(view, frame({ guidance: null, ego: null, limitKph: 0, fuelPct: null, outsideC: null }));
  assert.deepEqual(Object.keys(none.r.boxes).sort(), ["clock", "gears", "speed", "state", "strip"]);
  const trip = drawn(view, frame({ guidance: null, trip: TRIP }));
  assert.ok(trip.r.boxes.drive && !trip.r.boxes.turn && trip.texts.includes("18.4") && trip.texts.includes("This drive"));
  assert.ok(!drawn(view, frame({ guidance: null, trip: { ...TRIP, distance: 40 } })).r.boxes.drive, "nothing to say about a drive that has only begun");
  const line = drawn(view, frame({ route: [[0, -50], [0, 200], [-120, 210]] }));
  assert.ok(line.r.boxes.map, "without the phone's map, the way ahead as a line");
  const noTime = drawn(view, frame({ guidance: guidance({ goalTime: 0, goalDistance: 0 }) }));
  assert.ok(noTime.r.boxes.turn && !noTime.r.boxes.drive, "a turn without a destination: no arrival card");
});

test("parked, reversing and with the drive gone", () => {
  const view = roadView({ v: 0 });
  const parked = drawn(view, frame({ gear: "P", speedKph: 0, longActive: false, latActive: false, cruiseKph: 0, gap: 0, guidance: null }));
  assert.ok(parked.texts.includes("0") && parked.texts.includes("Manual driving") && !parked.texts.some((t) => /^Set /.test(t)));
  assert.ok(drawn(view, frame({ gear: "R", guidance: null, ego: { model: "traverse", lamps: 1, reverse: true } })).texts.includes("R"));
  const gone = drawn(view, frame({ live: false, speedKph: null, gear: "", cruiseKph: null, gap: 0, guidance: null }));
  assert.ok(gone.texts.includes("--") && !gone.texts.includes("Manual driving"), "no speed is not zero, and nobody says who drives");
});

test("an alert takes the cards' place and stays off our car", () => {
  const view = roadView({ alert: "Take control" });
  for (const size of [[1170, 540], [390, 844], [880, 800], [420, 260]]) {
    const { r, texts } = drawn(view, frame({ music: SONG }), size);
    assert.ok(texts.includes("Take control") && !r.boxes.music && !r.boxes.drive, `${size}`);
    const L = r.layout, vp = L.scene;
    assert.ok(L.alert.top > vp.horizon + vp.focal / M.EGO_DEPTH * vp.camH, `${size}: below our car`);
  }
});
test("an alert stands without a box: a sign and the title, the detail under it, a critical one larger on red; in reverse over our car", () => {
  for (const size of [[1170, 540], [390, 844], [880, 800], [420, 260], [320, 568]]) for (const pal of [FFSD_DARK, FFSD_LIGHT]) {
    const { canvas } = screen(), r = new FfsdRenderer(canvas, {}); r.resize(...size, 1); r.dark = pal.dark; r.layout = r.place();
    const L = r.layout, u = L.ui || 1, long = "Take control immediately, the road ahead cannot be seen any more";
    const seen = (alert, reverse = false, alertOpacity = 1) => {
      const out = { words: [], shade: null };
      r.p = { measure: (text, px) => wide(text, px), ellipsize: (text, px, _w, most) => (wide(text, px) <= most ? text : `${text.slice(0, Math.floor(most / px))}…`), circle: (x, y, d) => { out.sign = [x, y, d]; },
        ellipseShade: (x, y, w, h, stops) => { out.shade = [x, y, w, h, stops]; }, text: (text, x, y, px, _color, _weight, anchor) => out.words.push({ text, x, y, px, anchor }) };       // (a box would need more than these)
      r.withUi(() => r.drawAlert({ alert, alertOpacity }, pal, reverse)); return out;
    };
    const plain = seen({ text1: "Gap 2", status: 0 }), warn = seen({ text1: long, text2: "Watch the road", status: 1 }), critical = seen({ text1: "Brake", text2: "Collision risk", status: 2 });
    const [, title, detail] = critical.words;
    assert.equal(plain.words.length, 2); assert.equal(plain.words[1].text, "Gap 2"); assert.ok(title.px > plain.words[1].px && detail.y > title.y + title.px / 2);
    assert.notDeepEqual(critical.shade[4], plain.shade[4]);
    for (const { words } of [plain, warn, critical]) for (const { x, y, px, anchor, text } of words) {
      const w = wide(text, px), left = (anchor === "center" ? x - w / 2 : x) * u;
      assert.ok(y * u - px * u / 2 >= L.alert.top - 1 && y * u + px * u / 2 <= L.H, `${size} ${text} ${y * u}`); assert.ok(left >= 0 && left + w * u <= L.W + 0.5, `${size} ${text}`);
    }
    const back = seen({ text1: "Brake", text2: "Collision risk", status: 2 }, true);
    assert.ok(back.words.every(({ y }) => y * u < L.H * 0.35), `${size}: over our car`);
    assert.equal(seen({ text1: "", text2: "Only this", status: 1 }).words[1].text, "Only this"); assert.deepEqual(seen({ text1: "x" }, false, 0).words, []);
  }
});

// ---------- the words ----------
test("every word is in all three languages and none is written into the drawing", () => {
  const keys = [...Object.values(FFSD_WORDS).map(([key]) => key), "start_traverse_ffsd", "traverse_ffsd_load_failed", "traverse_pretty_lane"];
  const tables = Object.fromEntries(["ko", "en", "zh"].map((lang) => [lang, words(lang)]));
  for (const [lang, table] of Object.entries(tables)) {
    for (const key of keys) assert.ok(typeof table[key] === "string" && table[key], `${lang} ${key}`);
    assert.ok(/HLV/.test(table.remote_access_drive_views), lang);
    assert.deepEqual(Object.keys(table).filter((key) => key.startsWith("traverse_ffsd_") && !keys.includes(key)), [], "no word is left over");
  }
  for (const [key, plain] of Object.values(FFSD_WORDS)) {
    assert.equal(tables.en[key], plain, "without translations the words are the English ones");
    const holes = (text) => (text.match(/\{\w+\}/g) || []).sort();
    for (const lang of ["ko", "zh"]) assert.deepEqual(holes(tables[lang][key]), holes(plain), `${lang} ${key}`);
  }
  for (const name of ["ffsd_view.js", "ffsd_layout.js", "ffsd_data.js"]) {
    const code = file(`../src/features/drive/contents/traverse_live/${name}`).replace(/\/\*[\s\S]*?\*\/|\/\/.*$/gm, "");
    assert.doesNotMatch(code, /[\u3131-\uD79D\u4E00-\u9FFF]/, name);
    assert.doesNotMatch(code, /M\.(statusChip|turnLabel|remainingMinutes|naviStats|tripHeadline)/, `${name}: these are Korean only`);
  }
});

test("times, states and turns", () => {
  const say = ffsdWords(null);
  assert.deepEqual(timeParts(900, say), [["15", "min"]]);
  assert.deepEqual(timeParts(3600 + 23 * 60 + 40, say), [["1", "h"], ["24", "min"]]);
  assert.deepEqual([stateWord(true, true), stateWord(false, true), stateWord(true, false), stateWord(false, false)], ["both", "steer", "hold", "manual"]);
  assert.deepEqual([1, 2, 7, 8, 0, 99].map((info) => say(turnWord(info))), ["Turn left", "Turn right", "U-turn", "Destination", "Straight on", "Straight on"]);
  assert.equal(say("set", { speed: 60 }), "Set 60");
  assert.equal(ffsdWords({ getUIText() { throw new Error("no texts"); } })("arrival"), "arrival");
});

// ---------- the way ----------
// cereal.Event(carrotMan) from pycapnp on custom.capnp, 2026-12-28: routeTrafficTotalMeters 12000 and four sections (G to 3000 m,
// O to 6000, R to 7500, U to 12000), 9000 m to go
const TRAFFIC_BASE64 = "AAAAADUAAAAAAAAAAgABAAEAAAAAAAAAaQAAAAAAAAAAAAAAEgARAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAKCMAAIQDAAAAAAAAEAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA4C4AAPP///8AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAGQAAADIAAAAZAAAARwAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABuYXZkeQAAABAAAAABAAEAuAsAAAAAAAAZAAAAEgAAAHAXAAAAAAAAFQAAABIAAABMHQAAAAAAABEAAAASAAAA4C4AAAAAAAANAAAAEgAAAEcAAAAAAAAATwAAAAAAAABSAAAAAAAAAFUAAAAAAAAA";
const decode = (base64) => globalThis.CarrotRawCapnp.decodeHudEvent("carrotMan", Uint8Array.from(Buffer.from(base64, "base64")));

test("the route's traffic comes with carrotMan as it is, and is left out when it does not hold together", () => {
  assert.match(TRAVERSE_LIVE_DECODER_URL, /traverse-live-8$/, "the decoder's address changes with its table");
  const cm = decode(TRAFFIC_BASE64);
  assert.equal(cm.routeTrafficTotalMeters, 12000);
  assert.deepEqual(cm.routeTrafficSegments, [{ endM: 3000, status: "G" }, { endM: 6000, status: "O" }, { endM: 7500, status: "R" }, { endM: 12000, status: "U" }]);
  assert.deepEqual([cm.nGoPosDist, cm.externalNavigationSource, cm.nTBTTurnType], [9000, "navdy", 12], "the fields before it are where they were");
  assert.deepEqual(routeTraffic(cm), [{ from: 12000, to: 9000, level: "free" }, { from: 9000, to: 6000, level: "slow" }, { from: 6000, to: 4500, level: "jam" }, { from: 4500, to: 0, level: "unknown" }]);
  const some = (total, ...list) => routeTraffic({ routeTrafficTotalMeters: total, routeTrafficSegments: list.map(([endM, status]) => ({ endM, status })) });
  assert.equal(some(1000, [600, "G"], [500, "R"]), null, "ends go up");
  assert.equal(some(1000, [1200, "G"]), null, "no further than the way");
  assert.equal(some(1000, [900, "X"]), null, "a state nobody knows");
  assert.equal(some(1000, [1000, "U"]), null, "nothing known");
  assert.equal(some(0), null);
  assert.equal(routeTraffic(null), null);
});

test("the line fills as we drive although the messages only tell what is left, and its traffic stays where it is", () => {
  const done = new WayDone();
  assert.equal(done.update(10000, 0, 0), 0);
  let t = 0;
  for (let left = 9950; left >= 4000; left -= 50) done.update(left, left, t += 3);      // the phone's total is what is left
  assert.ok(near(done.update(4000, 4000, t += 3), 0.6));
  assert.ok(near(done.at(1000), 0.9), "1 km before the end is at nine tenths");
  assert.ok(near(done.update(4600, 4600, t += 3), 0.54), "a small way round keeps the line");
  for (let i = 0; i < 70; i++) done.update(4600, 4600, t += 1);
  assert.ok(near(done.update(2600, 2600, t += 1), 0.74), "out of a tunnel after a minute: driven, not another way");
  assert.equal(done.update(700, 700, t += 1), 0, "1.9 km in a second: another destination");
  assert.equal(done.update(30000, 30000, t += 1), 0);
  assert.equal(done.update(0, 0, t += 1), 0);
  assert.ok(near(new WayDone().update(9000, 12000, 0), 0.25), "a navigation that tells the whole way");
});

const EAST = 111194.9266 * Math.cos(37 * Math.PI / 180);
const at = (e, n) => ({ latitude: 37 + n / 111194.9266, longitude: 127 + e / EAST });
const navi = (car, points, over = {}) => ({ connected: true, vehicle: { ...at(car[0], car[1]), headingDeg: car[2] }, route: { present: true, polyline: points.map(([e, n]) => at(e, n)) }, ...over });
test("the way ahead is seen from our car, heading up, and glides between two positions", () => {
  const way = new WayAhead(), points = [[0, 0], [0, 1000], [-800, 1000], [-800, 3000]];
  const first = way.update(navi([0, 600, 0], points), 20, 10);
  assert.ok(first.some(([x, y]) => near(x, 0, 0.5) && near(y, 400, 0.5)), "the corner is 400 m on");
  assert.ok(first.some(([x, y]) => near(x, -800, 1) && near(y, 400, 1)), "and turns left");
  assert.ok(first[0][1] < -50, "it comes from behind us, though its points are far apart");
  const cn = navi([0, 600, 0], points), again = new WayAhead(), corner = (list) => list.find(([, y], i) => i && list[i - 1][1] < y)[1];
  let before = corner(again.update(cn, 20, 10));
  for (let i = 1; i <= 10; i++) { const now = corner(again.update(cn, 20, 10 + i * 0.1)); assert.ok(before - now > 0.3 && before - now < 2.6, `${before - now}`); before = now; }
  const next = corner(again.update(navi([0, 623, 0], points), 20, 11.1));
  assert.ok(before - next < 5 && next < before, "a new position is reached gently");
  const east = new WayAhead().update(navi([-300, 1000, 270], points), 20, 10);
  assert.ok(east.some(([x, y]) => near(x, 0, 1) && near(y, 500, 1)) && east.some(([x, y]) => x > 1000 && near(y, 500, 1)), "heading west, north is to the right");
});

test("a new way that begins and ends where the old one did is a new way all the same", () => {
  const way = new WayAhead(), left = [[0, 0], [-300, 500], [0, 1000]], right = [[0, 0], [300, 500], [0, 1000]], beside = (line) => line.find(([, y], i) => i && y >= 400)[0];
  assert.ok(way.update(navi([0, 0, 0], left), 20, 10) && beside(way.update(navi([0, 0, 0], left), 20, 10.1)) < -100);
  assert.ok(beside(way.update(navi([0, 0, 0], right), 20, 11)) > 100);
});

test("no line without a way, without a position, or far off it; the phone's own guidance puts the network's away", () => {
  const points = [[0, 0], [0, 1000]], way = new WayAhead();
  assert.equal(way.update(null, 20, 10), null);
  assert.equal(way.update(navi([0, 100, 0], points, { route: { present: false, polyline: [] } }), 20, 10), null);
  assert.equal(way.update(navi([0, 100, 0], points, { connected: false }), 20, 10), null);
  assert.equal(way.update({ ...navi([0, 100, 0], points), vehicle: { latitude: 0, longitude: 0 } }, 20, 10), null);
  assert.equal(way.update(navi([900, 100, 0], points), 20, 10), null, "900 m beside the way");
  assert.ok(way.update(navi([5, 100, 0], points), 20, 11));
  const st = new LiveState();
  st.onCarrotNavi(navi([0, 100, 0], points), 10);
  assert.ok(networkNavi(st, 10.5));
  st.onCarrotMan({ activeCarrot: 3, externalNavigationSource: "navdy" }, 10);
  assert.equal(networkNavi(st, 10.5), null);
});

test("each frame's own data: words, progress and traffic; no speed once the car's data stops", () => {
  const more = ffsdFeeds({ getUIText: (key) => words("ko")[key] }), st = new LiveState(), cm = decode(TRAFFIC_BASE64);
  st.onCarState({ vEgo: 15, gearShifter: "drive" }, 50); st.onCarrotMan(cm, 50);
  const now = more({ st, input: { guidance: guidance({ goalDistance: 9000 }) }, cn: null, live: true, t: 50.1 });
  assert.equal(now.say("arrival"), "도착");
  assert.ok(near(now.done, 0.25) && !("speedKph" in now) && now.route === null);
  assert.deepEqual(now.traffic.map((s) => [Math.round(s.from * 1000), Math.round(s.to * 1000), s.level]), [[0, 250, "free"], [250, 500, "slow"], [500, 625, "jam"], [625, 1000, "unknown"]]);
  const late = more({ st, input: { guidance: null }, cn: null, live: true, t: 52 });
  assert.deepEqual([late.speedKph, late.gear, late.traffic, late.done], [null, "", null, 0]);
});

// ---------- the mode ----------
test("HLV mode is offered right after pretty mode: on the start screen, in the panel, in every language", () => {
  assert.deepEqual([...TRAVERSE_LIVE_MODES], ["3d", "pretty", "ffsd"]);
  const html = file("../index.html"), places = ["btnStartTraverseLive", TRAVERSE_PRETTY_START_BUTTON_ID, TRAVERSE_FFSD_START_BUTTON_ID, "visionDisabledMessage"].map((id) => html.indexOf(`id="${id}"`));
  assert.ok(places.every((p, i) => p > 0 && (!i || p > places[i - 1])));
  assert.deepEqual(["ko", "en", "zh"].map((lang) => words(lang).start_traverse_ffsd), ["HLV 모드", "HLV mode", "HLV 模式"]);
});

/** Enough of a page for the content: elements that remember their children, classes and listeners. */
function page() {
  const made = [];
  const element = (tag) => {
    const classes = new Set(), el = { tag, children: [], style: { setProperty() {} }, dataset: {}, listeners: {}, textContent: "", ownerDocument: null,
      classList: { add: (c) => classes.add(c), remove: (c) => classes.delete(c), contains: (c) => classes.has(c), toggle(c, on = !classes.has(c)) { on ? classes.add(c) : classes.delete(c); return on; } },
      append(...more) { this.children.push(...more); }, appendChild(one) { this.children.push(one); }, setAttribute() {}, removeAttribute() {}, replaceChildren() {}, remove() {},
      addEventListener(name, call) { (this.listeners[name] ||= []).push(call); }, removeEventListener() {}, closest: () => null,
      getBoundingClientRect: () => ({ left: 0, top: 0, right: 844, bottom: 390, width: 844, height: 390 }), clientWidth: 844, clientHeight: 390 };
    el.ownerDocument = doc; made.push(el);
    return el;
  };
  const doc = { readyState: "complete", listeners: {}, createElement: (tag) => element(tag), querySelectorAll: () => [], addEventListener(name, call) { (this.listeners[name] ||= []).push(call); }, removeEventListener() {}, getElementById: (id) => made.find((el) => el.id === id) || null };
  doc.documentElement = element("html"); doc.head = element("head"); doc.body = element("body");
  return { doc, made, element };
}
test("its buttons start it: the pretty bundle with mode ffsd, the buttons at the top only after a tap", async () => {
  const { doc, made, element } = page(), asked = [], live = { start() {}, destroy() { asked.push("gone"); }, status: () => ({}), resize() {} };
  let options = null;
  const target = { document: doc, addEventListener() {}, removeEventListener() {}, getUIText: (_key, fallback) => fallback, setTimeout: () => 0, clearTimeout() {}, CarrotRawCapnp: {},
    CarrotTraversePretty: { createView: (given) => { options = given; asked.push(options.mode, options.createRoad); return live; } }, CarrotTraverseFfsd3d: { createRoad: "3D" }, fetch: () => { throw new Error("no models for HLV mode"); } };
  const content = createTraverseLiveContent({ target, driveContentApi: { create: (_id, spec) => spec } });
  content.mount(element("div")); content.activate();
  const labels = made.filter((el) => el.tag === "button" && /^▶/.test(el.textContent)).map((el) => el.textContent);
  assert.deepEqual(labels, ["▶ 3D View", "▶ Pretty mode", "▶ HLV mode"]);
  const button = made.find((el) => el.textContent === "▶ HLV mode"), actions = made.find((el) => el.className === "ctl-actions");
  button.listeners.click[0]();
  await new Promise((ok) => setTimeout(ok, 0));
  assert.deepEqual([asked, content.status().mode, content.status().error], [["ffsd", "3D"], "ffsd", ""]);
  assert.ok(actions.classList.contains("ctl-actions--auto") && !actions.hidden);
  // it is told how much of its corner the buttons take: nothing until a tap brings them
  const root = made.find((el) => el.className === "ctl-content"), take = options.buttonsTake; actions.getBoundingClientRect = () => ({ left: 700 });
  assert.equal(take(), 0); root.listeners.pointerdown[0]({}); assert.equal(take(), 844 - 700);
  content.deactivate();
  assert.deepEqual(asked, ["ffsd", "3D", "gone"]);
});

test("a view that cannot start leaves nothing behind: the buttons are there again, and nothing goes on receiving", async () => {
  const { doc, made, element } = page(), did = [];
  const target = { document: doc, addEventListener() {}, removeEventListener() {}, getUIText: (_key, fallback) => fallback, setTimeout: () => 0, clearTimeout() {}, CarrotRawCapnp: {}, console: { warn() {} },
    CarrotTraversePretty: { createView: () => ({ start() { did.push("start"); throw new Error("no"); }, destroy() { did.push("destroy"); }, status: () => ({}), resize() {} }) }, CarrotTraverseFfsd3d: { createRoad: "3D" } };
  const content = createTraverseLiveContent({ target, driveContentApi: { create: (_id, spec) => spec } });
  content.mount(element("div")); content.activate();
  const button = made.find((el) => el.textContent === "▶ HLV mode"), panel = made.find((el) => el.className === "ctl-panel");
  button.listeners.click[0](); await new Promise((ok) => setTimeout(ok, 0));
  assert.deepEqual(did, ["start", "destroy"]); assert.ok(!panel.hidden && !button.disabled && content.status().error);
  button.listeners.click[0](); await new Promise((ok) => setTimeout(ok, 0));
  assert.deepEqual(did, ["start", "destroy", "start", "destroy"], "it can be tried again");
});

/** HLV mode itself in a page of our own. road3d: what stands in for the 3D road. */
test("a start that was called off and fails later touches nothing of the view that is on the screen by then", async () => {
  const { doc, made, element } = page(), did = [], view = { start() { did.push("start"); }, destroy() { did.push("destroy"); }, status: () => ({ running: true }), resize() {} };
  let fail; const models = new Promise((_, no) => { fail = no; });
  const target = { document: doc, addEventListener() {}, removeEventListener() {}, getUIText: (_key, fallback) => fallback, setTimeout: () => 0, clearTimeout() {}, CarrotRawCapnp: {}, console: { warn() { did.push("warn"); } },
    CarrotTraverseLive: { createView: () => assert.fail("no 3D view") }, CarrotTraversePretty: { createView: () => view }, CarrotTraverseFfsd3d: { createRoad: "3D" }, fetch: () => models };
  const content = createTraverseLiveContent({ target, driveContentApi: { create: (_id, spec) => spec } }), press = (label) => made.find((el) => el.textContent === `▶ ${label}`).listeners.click[0](), soon = () => new Promise((ok) => setTimeout(ok, 0));
  content.mount(element("div")); content.activate();
  press("3D View"); await soon(); content.deactivate(); content.activate();       // away and back again while its models still load
  press("HLV mode"); await soon();
  assert.deepEqual([did, content.status().mode], [["start"], "ffsd"]);
  fail(new Error("the network is gone")); await soon();
  assert.deepEqual([did, content.status().mode, content.status().error, content.status().view], [["start"], "ffsd", "", { running: true }]);
});

function ffsdPage(road3d, over = {}) {
  const { doc, made, element } = page(), sockets = [], frames = [], warned = [], make = doc.createElement;
  doc.createElement = (tag) => { const el = make(tag); return Object.assign(el, { prepend(one) { this.children.unshift(one); }, remove() { this.gone = true; }, setPointerCapture() {} }, tag === "canvas" ? { getContext: screen().canvas.getContext } : {}, over[tag]); };
  class WebSocket { constructor(url) { this.url = url; sockets.push(this); } close() { this.closed = true; } }
  const target = { document: doc, addEventListener() {}, removeEventListener() {}, getUIText: (key) => words("ko")[key] || "", setTimeout: () => 0, clearTimeout() {}, console: { warn: (...said) => warned.push(said.at(-1)) }, devicePixelRatio: 1,
    requestAnimationFrame: (call) => frames.push(call), cancelAnimationFrame() {}, fetch: async () => ({ ok: false }) }, was = globalThis.WebSocket;
  globalThis.WebSocket = WebSocket;
  try { return { made, sockets, frames, warned, view: createFfsdView({ target, root: doc.createElement("div"), socketBase: "ws://comma", sprites: {}, createRoad: ({ canvas }) => Object.assign(road3d, { canvas, behind: -10 }) }) }; } finally { globalThis.WebSocket = was; }
}
test("a 3D road that fails, be it at its first size or while it draws, is put away with all it holds, and the road is drawn flat", () => {
  for (const [name, broken] of [["resize", { resize() { throw new Error("resize"); } }], ["draw", { draw() { throw new Error("draw"); } }]]) {
    let gone = 0;
    const { view, sockets, frames, warned } = ffsdPage({ resize() {}, draw: () => true, dispose() { gone++; }, ...broken });
    view.renderer.sprites = null;
    assert.equal(view.start(), true, name); assert.equal(sockets.length, 1);
    frames.pop()(performance.now() + 50);
    assert.deepEqual([gone, view.renderer.road3d, view.renderer.sight, warned.map((e) => e.message)], [1, null, null, [name]]);
    frames.pop()(performance.now() + 100); assert.ok(view.status().running);
    view.destroy(); assert.deepEqual([gone, sockets[0].closed], [1, true]);
  }
});

test("a view that has no size to begin with asks the comma for nothing", () => {
  const { view, sockets } = ffsdPage({ resize() {}, draw: () => true, dispose() {} });
  view.renderer.place = () => { throw new Error("no place"); };
  assert.throws(() => view.start(), /no place/); assert.deepEqual([sockets.length, view.status().running], [0, false]);
  assert.equal(view.destroy(), true);
});

test("the start screen's button opens it in the vision slot", () => {
  const { doc, element } = page(), moved = [];
  const ids = [TRAVERSE_PRETTY_START_BUTTON_ID, TRAVERSE_FFSD_START_BUTTON_ID].map((id) => Object.assign(element("button"), { id }));
  const target = { document: doc, addEventListener() {}, getUIText: (key, fallback) => words("ko")[key] || fallback,
    DriveWorkspaceRuntime: { replaceContent: (...args) => { moved.push(args); return true; }, slotForContent: () => null } };
  assert.equal(installTraverseLiveLauncher(target), true);
  assert.deepEqual(ids.map((b) => b.textContent), ["▶ 이쁘니 모드", "▶ HLV 모드"]);
  let stopped = 0;
  doc.listeners.click[0]({ target: { closest: (query) => (query === `#${TRAVERSE_FFSD_START_BUTTON_ID}` ? ids[1] : null) }, preventDefault: () => { stopped += 1; } });
  assert.deepEqual([moved, stopped], [[["vision", "traverse_live"]], 1]);
});

test("by day and by night like pretty mode, remembered under its own key", () => {
  assert.equal(ffsdPalette(true), FFSD_DARK);
  assert.equal(ffsdPalette(false), FFSD_LIGHT);
  assert.ok(!FFSD_DARK.chevron && FFSD_LIGHT.chevron);
  const source = file("../src/features/drive/contents/traverse_live/ffsd_view.js");
  assert.match(source, /themeKey: 'carrot\.ffsd\.theme'/);
  assert.equal(typeof createFfsdView, "function");
  assert.match(file("../src/entries/traverse_pretty.js"), /options\.mode === "ffsd" \? createFfsdView\(options\) : createPrettyView\(options\)/);
  // the day's chevrons drift forward, one step apart
  const scene = ffsdLayout(1170, 540).scene, path = roadView().path, tips = (moved) => pathChevrons(scene, path, 60, moved).map((pts) => pts[1][1]);
  assert.ok(tips(0).length > 8 && tips(1).every((y, i) => y < tips(0)[i]));
  assert.deepEqual(tips(CHEVRON_STEP_M), tips(0));
});

test("every drawing method HLV mode calls exists in it or in pretty mode", () => {
  const read = (name) => file(`../src/features/drive/contents/traverse_live/${name}`);
  const methods = (src) => new Set([...src.matchAll(/^ {2}(?:async\s+)?([A-Za-z_]\w*)\s*\([^)]*\)\s*\{/gm)].map((m) => m[1]));
  const own = read("ffsd_view.js"), known = new Set([...methods(own), ...methods(read("pretty_view.js"))]);
  assert.deepEqual([...new Set([...own.matchAll(/\b(?:this|super)\.([A-Za-z_]\w*)\(/g)].map((m) => m[1]))].filter((name) => !known.has(name) && !["say"].includes(name)), []);
});
