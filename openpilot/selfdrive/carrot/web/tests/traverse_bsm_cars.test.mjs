import assert from "node:assert/strict";
import test from "node:test";

import { BsmCars, bsmReading, sideLaneY, withHistory } from "../src/features/drive/contents/traverse_live/bsm_cars.js";
import { LiveState, seenBeside } from "../src/features/drive/contents/traverse_live/state.js";
import { LaneFilter } from "../src/features/drive/contents/traverse_live/lanes.js";
import { Tracker } from "../src/features/drive/contents/traverse_live/tracker.js";

// 0x142 BCMBlindSpotMonitor: byte0 bit6 left / bit7 right lit, byte4 / byte5 that side's approach speed (km/h, signed)
const frame = (left, right, l4 = 0, r5 = 0) => Uint8Array.from([(left ? 0x40 : 0) | (right ? 0x80 : 0), 0, 0, 0, l4, r5, 0x4c]);
const kph = (v) => (v < 0 ? 256 + v : v);

function run(cars, t0, t1, f, objs = () => [], step = 0.1) {
  let out = [];
  for (let t = t0; t <= t1 + 1e-9; t += step) out = cars.update(+t.toFixed(3), f(t), [3.6, -3.6], objs(t));
  return out;
}

test("bsmReading: lit bits, approach speed, 0x80 beside, 0 gone", () => {
  assert.deepEqual(bsmReading(frame(false, false), 0), { kind: "off", kph: null });
  assert.deepEqual(bsmReading(frame(true, false, 0x1a), 0), { kind: "speed", kph: 26 });
  assert.deepEqual(bsmReading(frame(true, false, 0xf4), 0), { kind: "speed", kph: -12 });
  assert.deepEqual(bsmReading(frame(false, true, 0, 0x80), 1), { kind: "beside", kph: null });
  assert.deepEqual(bsmReading(frame(true, true, 0, 0x80), 0), { kind: "gone", kph: null });
  assert.deepEqual(bsmReading(frame(false, true, 0x1a, 0x13), 0), { kind: "off", kph: null });   // left speed byte without the lit bit
  assert.deepEqual(bsmReading(null, 0), { kind: "off", kph: null });
});

test("a car coming from behind starts far back, moves at its speed and stops up front", () => {
  const cars = new BsmCars();
  let out = cars.update(0, frame(true, false, kph(20)), [3.6, -3.6], []);
  const start = cars.g[0].x;
  // lit 5.2 s before the radar's spot (the first update also moves it one 0.1 s step)
  assert.ok(Math.abs(start - (7.8 - (20 / 3.6) * 5.2 + (20 / 3.6) * 0.1)) < 1e-6, String(start));
  out = run(cars, 0.1, 2.0, () => frame(true, false, kph(20)));
  assert.ok(Math.abs(cars.g[0].x - (start + (20 / 3.6) * 2.0)) < 0.05, String(cars.g[0].x));
  assert.equal(out.length, 1);
  assert.equal(out[0].side, 0);
  assert.equal(out[0].y, 3.6);
  assert.equal(out[0].kph, 20);
  assert.ok(out[0].alpha > 0.99);
  out = run(cars, 2.1, 4.9, () => frame(true, false, 0x80));   // beside: keeps going, no speed shown
  assert.equal(cars.g[0].x, 2.0);
  assert.equal(out[0].kph, null);
  out = run(cars, 5.0, 5.5, () => frame(true, false, 0));      // 0 while lit: it has gone
  assert.equal(out.length, 0);
  assert.equal(cars.g[0], null);
});

test("the front radar taking over the car hides the estimate for the rest of the event", () => {
  const cars = new BsmCars();
  run(cars, 0, 4.0, () => frame(false, true, 0, kph(15)));
  assert.equal(cars.g[1].x, 2.0);
  // the radar now draws a car 7.5 m ahead in the right lane, pulling away at +4 m/s
  const radar = (t) => [{ x: 7.5 + 4 * (t - 4.1), y: -3.5, alpha: 1, h: [4, 3, 2, 1, 0].map((i) => [t - 0.1 * i, 7.5 + 4 * (t - 4.1 - 0.1 * i), -3.5]) }];   // oldest first, as the tracker keeps it
  let out = run(cars, 4.1, 4.8, () => frame(false, true, 0, 0x80), radar);
  assert.equal(out.length, 0);
  assert.equal(cars.g[1].passed, true);
  out = run(cars, 4.9, 6.0, () => frame(false, true, 0, 0x80));   // radar car gone ahead, zone still lit: stays hidden
  assert.equal(out.length, 0);
});

test("a car we pass goes on from where the view last drew it, falling back", () => {
  const cars = new BsmCars();
  const h = (t) => [4, 3, 2, 1, 0].map((i) => [t - 0.1 * i, 9 - 3.5 * (t - 0.1 * i), 3.5]);
  run(cars, 0, 1.0, () => frame(false, false), (t) => [{ x: 9 - 3.5 * t, y: 3.5, alpha: 1, h: h(t) }]);
  // the radar loses it at x 5.5; the zone lights 2 s later
  let out = run(cars, 1.1, 3.0, () => frame(false, false));
  assert.equal(out.length, 0);
  out = cars.update(3.1, frame(true, false, 0x80), [3.6, -3.6], []);
  const { x: x0, v: v0 } = cars.g[0];
  assert.ok(Math.abs(v0 + 3.5) < 0.2, String(v0));
  assert.ok(x0 < 5.5 - 3.5 * 2.0 + 0.5 && x0 > 5.5 - 3.5 * 2.2 - 0.5, String(x0));
  out = run(cars, 3.2, 4.0, () => frame(true, false, kph(-10)));
  assert.ok(cars.g[0].x < x0 - 2, String(cars.g[0].x));
  assert.equal(out[0].kph, -10);
});

test("0x80 with nothing known: beside us; a long 0x80 settles there", () => {
  const cars = new BsmCars();
  let out = run(cars, 0, 1.0, () => frame(false, true, 0, 0x80));
  assert.equal(cars.g[1].x, -4.0);
  assert.equal(out[0].kph, null);
  out = run(cars, 1.1, 2.0, () => frame(false, true, 0, kph(30)));
  out = run(cars, 2.1, 16.0, () => frame(false, true, 0, 0x80));
  assert.ok(Math.abs(cars.g[1].x + 4.0) < 0.3, String(cars.g[1].x));
  assert.ok(Math.abs(cars.g[1].v) < 0.1, String(cars.g[1].v));
});

test("a new speed after a while beside, the estimate up front: the next car starts behind", () => {
  const cars = new BsmCars();
  run(cars, 0, 4.0, () => frame(true, false, kph(25)));
  run(cars, 4.1, 5.5, () => frame(true, false, 0x80));
  const first = cars.g[0];
  assert.equal(first.x, 2.0);
  const out = cars.update(5.6, frame(true, false, kph(18)), [3.6, -3.6], []);
  assert.notEqual(cars.g[0], first);
  assert.ok(cars.g[0].x < -15, String(cars.g[0].x));
  assert.ok(out.some((o) => o.key === `bsm0-${first.uid}`));   // the first one fades out where it was
});

test("sideLaneY: the next lane's centre from the drawn lines, else 3.6 m", () => {
  const ln = (y, prob = 0.9) => ({ pts: [[-5, y], [0, y], [10, y]], prob });
  const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-9, `${a} vs ${b}`);
  near(sideLaneY([ln(5.4), ln(1.8), ln(-1.8), ln(-5.4)], 0), 3.6);
  near(sideLaneY([ln(5.6), ln(1.7), ln(-1.7), ln(-5.0)], 1), -3.35);
  near(sideLaneY([ln(5.4, 0.1), ln(1.6), ln(-1.8), ln(-5.4, 0.1)], 0), 3.4);
  assert.equal(sideLaneY([], 0), 3.6);
  assert.equal(sideLaneY(null, 1), -3.6);
});

test("buildFrame draws the estimated car next to us from the CAN 0x142 the view already receives (view.js)", async () => {
  const { buildFrame } = await import("../src/features/drive/contents/traverse_live/view.js");
  const st = new LiveState();
  st.onCarState({ vEgo: 25, leftBlindspot: true, gearShifter: "drive" }, 1);
  st.onCanFrames([{ bus: 0, addr: 0x142, age: 0, d: frame(true, false, 0x80) }], 1);
  const cars = new BsmCars();
  const { fr } = buildFrame(st, new LaneFilter(), new Tracker(), 1, cars);
  const est = fr.objs.filter((o) => o.bsm === 0);
  assert.equal(est.length, 1);
  assert.equal(est[0].x, -4.0);
  assert.equal(est[0].y, 3.6);
  assert.deepEqual(fr.bsm, [true, false]);
  const plain = buildFrame(st, new LaneFilter(), new Tracker(), 1).fr;   // without BsmCars: unchanged
  assert.equal(plain.objs.length, 0);
});

test("pretty mode: the estimated car joins the cars with the blind spot glow and a speed label entry", async () => {
  const { prettyInput } = await import("../src/features/drive/contents/traverse_live/pretty_view.js");
  const st = new LiveState();
  const xs = Array.from({ length: 33 }, (_, i) => i * 3);
  const line = (y) => ({ x: xs, y: xs.map(() => y) });
  st.onModel({ laneLines: [line(-5.4), line(-1.8), line(1.8), line(5.4)], laneLineProbs: [0.6, 0.9, 0.9, 0.6],
    roadEdges: [line(-7), line(7)], position: line(0) }, 10);
  st.onCarState({ vEgo: 25, rightBlindspot: true, gearShifter: "drive" }, 10);
  const memo = { cars: new BsmCars(), hist: new Map() };
  let input;
  for (let i = 0; i <= 10; i++) {
    const t = 10 + i * 0.1;
    st.onCanFrames([{ bus: 0, addr: 0x142, age: 0, d: frame(false, true, 0, 0x80) }], t);
    input = prettyInput(st, t, [0, 0, 0, 0], Date.now(), {}, memo);
  }
  const car = input.cars.find((c) => c.key.startsWith("bsm1-"));
  assert.ok(car, JSON.stringify(input.cars));
  assert.equal(car.forward, -4.0);
  assert.ok(Math.abs(car.lateral - 3.6) < 1e-9, String(car.lateral));   // right lane: lateral right-positive here
  assert.equal(car.blindspot, true);
  assert.ok(car.speed >= 10);
  assert.deepEqual(input.bsmCars.map((b) => [b.side, b.kph]), [[1, null]]);
  const plain = prettyInput(st, 11.1, [0, 0, 0, 0], Date.now(), {});
  assert.equal(plain.cars.length, 0);
  assert.equal(plain.bsmCars, undefined);
  // the history helper keeps 0.6 s per key and drops keys not seen for a second
  const hist = new Map();
  withHistory(hist, 1, [{ key: "r1", x: 5, y: 3 }]);
  const [o] = withHistory(hist, 1.3, [{ key: "r1", x: 4, y: 3 }]);
  assert.deepEqual(o.h, [[1, 5, 3], [1.3, 4, 3]]);
  withHistory(hist, 2.5, []);
  assert.equal(hist.size, 0);
});

// Seen through our windows by the driver camera (roadMarks.leftBeside / rightBeside, tools/jetlink/hud_sides.py)
test("somebody seen through our window is drawn beside us, also in a car without blind spot lamps, and without their red", () => {
  const cars = new BsmCars();
  let out = [];
  for (let t = 0; t <= 1; t += 0.1) out = cars.update(t, null, [3.6, -3.6], [], [true, false]);
  assert.deepEqual(out.map((c) => [c.side, c.x, c.y, c.kph, c.lamp]), [[0, -4, 3.6, null, false]]);
  out = cars.update(1.1, frame(true, false, 0x80), [3.6, -3.6], [], [true, false]);   // the lamp too: the same car
  assert.deepEqual(out.map((c) => [c.key, c.lamp]), [["bsm0-1", true]]);
  for (let t = 1.2; t <= 2; t += 0.1) out = cars.update(t, null, [3.6, -3.6], [], [false, false]);
  assert.equal(out.length, 0);
  // the lamp's speed counts for more than being seen
  const both = new BsmCars();
  both.update(0, frame(true, false, kph(20)), [3.6, -3.6], [], [true, false]);
  assert.ok(both.g[0].x < -15);
});

test("somebody seen through our window is drawn also when another one is ahead of him in that lane", () => {
  const cars = new BsmCars(), hist = new Map();
  let out = [];
  for (let i = 0; i <= 20; i++) { const t = i / 10; out = cars.update(t, null, [3.6, -3.6], withHistory(hist, t, [{ key: "r1", x: 10.8 - 0.4 * t, y: 3.6 }]), [t > 0.5, false]); }
  assert.deepEqual(out.map((c) => [c.x, c.alpha, c.window]), [[-4, 1, true]]);
  for (let i = 21; i <= 30; i++) { const t = i / 10; out = cars.update(t, null, [3.6, -3.6], withHistory(hist, t, [{ key: "r1", x: 3, y: 3.6 }]), [true, false]); }
  assert.equal(out.length, 0);   // that is himself
});

test("what the driver camera shows holds only for as long as it is new", () => {
  const st = new LiveState(), eof = 5_000_000_000n;
  const say = (more) => ({ valid: true, timestampEof: eof, madeAt: eof, speed: 0, yawRate: 0, laneWidth: 0, besideEof: eof - 200_000_000n, leftBeside: true, rightBeside: false, ...more });
  assert.deepEqual(seenBeside(st, 10), [false, false]);
  st.rm = say({}); st.rx.roadMarks = 10;
  assert.deepEqual(seenBeside(st, 10.3), [true, false]);
  assert.deepEqual(seenBeside(st, 10.8), [false, false]);
  st.rm = say({ timestampEof: eof, madeAt: eof + 300_000_000n });       // the message was long in the making: by when he was seen, not by it
  assert.deepEqual([seenBeside(st, 10.1), seenBeside(st, 10.3)], [[true, false], [false, false]]);
  const slow = new LiveState();                                         // and long on its way: the others came sooner
  slow.onRoadMarks(say({ timestampEof: eof - 1_000_000_000n, madeAt: eof - 1_000_000_000n, besideEof: 0n }), 9);
  slow.onRoadMarks(say({}), 10.4);
  assert.deepEqual([seenBeside(slow, 10.45), seenBeside(slow, 10.55)], [[true, false], [false, false]]);
  for (const old of [{ besideEof: 0n }, { besideEof: eof - 900_000_000n }, { valid: false }, { besideEof: undefined, leftBeside: undefined }]) {
    st.rm = say(old);
    assert.deepEqual(seenBeside(st, 10.1), [false, false]);
  }
});

test("pretty mode: who is seen through our window stands there without the blind spot glow", async () => {
  const { prettyInput } = await import("../src/features/drive/contents/traverse_live/pretty_view.js");
  const st = new LiveState(), memo = { cars: new BsmCars(), hist: new Map() };
  const xs = Array.from({ length: 33 }, (_, i) => i * 3), line = (y) => ({ x: xs, y: xs.map(() => y) });
  let input;
  for (let i = 0; i <= 10; i++) {
    const t = 10 + i * 0.1;
    st.onCarState({ vEgo: 25, gearShifter: "drive" }, t);
    st.onModel({ laneLines: [line(-5.4), line(-1.8), line(1.8), line(5.4)], laneLineProbs: [0.6, 0.9, 0.9, 0.6], roadEdges: [line(-7), line(7)], position: line(0) }, t);
    st.rm = { valid: true, timestampEof: 5e9, besideEof: 5e9, leftBeside: false, rightBeside: true }; st.rx.roadMarks = t;
    input = prettyInput(st, t, [0, 0, 0, 0], Date.now(), {}, memo);
  }
  const car = input.cars.find((c) => c.key.startsWith("bsm1-"));
  assert.ok(car, JSON.stringify(input.cars));
  assert.equal(car.blindspot, false);
  assert.ok(car.lateral > 2 && car.forward === -4);
});
