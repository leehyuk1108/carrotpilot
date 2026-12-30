import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import * as M from "../src/features/drive/contents/traverse_live/pretty_model.js";
import { AutoView, Camera, EGO_LENGTH_M, EGO_MIDDLE_M, HAND, Sight, ZOOM, basePose, curveAhead, driveZoom, carShare, hushed, junctionAhead, roadWidth, topPoses, viewBase } from "../src/features/drive/contents/traverse_live/ffsd_camera.js";
import { ffsdLayout } from "../src/features/drive/contents/traverse_live/ffsd_layout.js";
import { CAR_SCALE } from "../src/features/drive/contents/traverse_live/ffsd_look.js";
import { LAMPS, readMesh, rolled } from "../src/features/drive/contents/traverse_live/ffsd_mesh.js";
import { followFingers } from "../src/features/drive/contents/traverse_live/ffsd_touch.js";
import { FfsdRenderer } from "../src/features/drive/contents/traverse_live/ffsd_view.js";
import { loadFfsdRoad3d } from "../src/features/drive/contents/traverse_live/content.js";

const near = (a, b, e = 1e-6) => Math.abs(a - b) <= e, RAD = Math.PI / 180;
const scene = (w = 1170, h = 540) => ffsdLayout(w, h, { cards: 2 }).scene;
const SCREENS = [[1170, 540], [844, 390], [1920, 480], [390, 844], [768, 1024], [880, 800]];

// ---------- what it sees ----------
test("the first view is the lens the layout asks for, but nearer: its tilt and the horizon where they belong, our car's middle where it was, and all so much larger", () => {
  for (const [w, h] of SCREENS) {
    const L = ffsdLayout(w, h, { cards: 2 }), vp = L.scene, base = viewBase(vp), sight = new Sight(base, basePose(base)), { eye, back, tilt, focal, cy } = vp.lens, size = CAR_SCALE / 0.92 / (w > h ? 2.2 : 1.3), middle = back + EGO_LENGTH_M / (CAR_SCALE / 0.92) / 2;
    assert.ok(near(sight.tilt, tilt, 1e-9) && near(sight.at(0, 1e7).y, vp.horizon, 0.01) && near(vp.horizon, L.H * (w > h ? 0.18 : w / h < 0.8 ? 0.28 : 0.18), 1e-6), `${w}x${h}`);
    for (const forward of [-3.2, 0, 8, 30, 74, 140]) for (const lateral of [-9, 0, 5.1]) for (const height of [0, 1.7, 5.2]) {
      const far = (forward - EGO_MIDDLE_M) / size + middle, down = eye - height / size, depth = far * Math.cos(tilt) + down * Math.sin(tilt), at = sight.at(lateral, forward, height);
      assert.ok(near(at.x, vp.cx + focal * lateral / size / depth, 1e-6) && near(at.y, cy + focal * (down * Math.cos(tilt) - far * Math.sin(tilt)) / depth, 1e-6), `${w}x${h} ${forward} ${lateral} ${height}`);
    }
  }
});

test("three.js gets the same camera: its matrices put a point where Sight does, whichever way it looks", () => {
  const vp = scene(), base = viewBase(vp);
  for (const pose of [{}, { yaw: 1.1, pitch: 0.3 }, { yaw: -2.5, pitch: 1.4, ln: 0.6, ahead: 9, side: -4 }]) {
    const sight = new Sight(base, { ...basePose(base), ...pose }), { view, projection } = sight.matrices();
    const times = (m, v) => [0, 1, 2, 3].map((r) => m[r] * v[0] + m[4 + r] * v[1] + m[8 + r] * v[2] + m[12 + r] * v[3]);
    for (const [lateral, forward, height] of [[0, 20, 0], [3, 12, 1.5], [-2, 30, 0]]) {
      const at = sight.at(lateral, forward, height), clip = times(projection, times(view, [lateral, height, -forward, 1]));
      if (!at.seen) continue;
      assert.ok(near((clip[0] / clip[3] + 1) / 2 * vp.w, at.x, 1e-6) && near((1 - clip[1] / clip[3]) / 2 * vp.h, at.y, 1e-6));
    }
  }
});

test("our car is large on every screen, on the way and at a stop, and stays above what is written at the bottom", () => {
  for (const [w, h] of SCREENS) for (const [kph, least] of [[30, 0.19], [55, 0.17], [110, 0.12], [0, 0.11]]) {
    const vp = scene(w, h), base = viewBase(vp), auto = new AutoView(); for (let i = 0; i < 60; i++) auto.update({ kph, reverse: false, width: 10.5, bend: 0 }, 1 / 60);
    const S = new Sight(base, auto.pose(base, topPoses(base))), end = S.at(0, M.REAR_M).y, nose = S.at(0, M.REAR_M + EGO_LENGTH_M, kph ? 1.4 : 0.8).y, wide = 2 * S.at(0, EGO_MIDDLE_M).k * CAR_SCALE;
    assert.ok((end - nose) / base.H > least, `${w}x${h}, ${kph} km/h: ${(end - nose) / base.H} of the height`); assert.ok(end <= base.low + 0.5, `${w}x${h}, ${kph} km/h: over the words`); assert.ok(wide / base.W < 0.45, `${w}x${h}, ${kph} km/h: ${wide / base.W} of the width`);
  }
});

test("at a stop we look down on our car, a little below the middle, and the road shows ahead of it", () => {
  for (const [w, h] of SCREENS) {
    const base = viewBase(scene(w, h)), { stop, reverse } = topPoses(base), at = new Sight(base, stop), back = new Sight(base, reverse);
    assert.ok(near(stop.pitch, 52 * RAD) && near(reverse.pitch, 78 * RAD));
    const car = at.at(0, EGO_MIDDLE_M).y / base.H, ahead = at.at(0, EGO_MIDDLE_M + 2.4 + (w > h ? 12 : 15)).y / base.H;
    assert.ok(car > 0.5 && car < 0.7 && ahead > 0.02 && ahead < 0.3, `${w}x${h}: ${car} ${ahead}`);
    assert.ok(back.at(0, EGO_MIDDLE_M - 2.4 - 7).y < base.H, "in reverse the road behind us shows");
  }
});

// ---------- by itself ----------
test("with a junction ahead we look less far down, our car as large but lower, until its far kerb is on the screen; only where that is not enough it goes further away", () => {
  for (const [w, h] of SCREENS) {
    const base = viewBase(scene(w, h)), tops = topPoses(base), y = (pose, x) => new Sight(base, pose).at(0, x).y / base.H, junction = (to) => tops.along(tops.reach(to));
    for (const to of [25, 45, 60]) {
      const one = junction(to), top = y(one, EGO_MIDDLE_M + to);
      assert.ok(one.ln >= tops.stop.ln - 1e-9 && one.ln <= tops.stop.ln + Math.log(1.15) && one.pitch >= 37.9 * RAD && one.pitch <= tops.stop.pitch, `${w}x${h}, ${to} m: ${one.ln - tops.stop.ln}, ${one.pitch / RAD}`);
      assert.ok(top > 0.06 && top < 0.5, `${w}x${h}, ${to} m: the far kerb is there, ${top}`);
      assert.ok(y(one, EGO_MIDDLE_M) > y(one, EGO_MIDDLE_M + 5), "ahead is up");
    }
    assert.ok(junction(60).ln >= junction(25).ln && junction(60).pitch <= junction(25).pitch);
    for (let to = 1, was = junction(0); to < 70; was = junction(to), to++) for (const k of ["ln", "pitch", "aim"]) assert.ok(Math.abs(junction(to)[k] - was[k]) < 0.06, `${w}x${h}: ${k} at ${to} m`);
    const car = y(junction(45), EGO_MIDDLE_M), far = y(junction(25), EGO_MIDDLE_M + 25);
    for (const [k, v] of Object.entries(junction(2))) assert.ok(near(v, tops.stop[k]), `what is on the screen anyway changes nothing: ${k}`);
    assert.ok(car > y(tops.stop, EGO_MIDDLE_M) && car > 0.53 && car < 0.8, `our car stands lower: ${car}`);
    assert.ok(far > 0.02 && far < 0.5, `${w}x${h}: the far kerb is there, ${far}`);
  }
  assert.equal(junctionAhead({ road: null }), null);
  const side = (at, over) => ({ alpha: 1, at, to: at + 12, ...over });
  assert.equal(junctionAhead({ road: { sides: [side(-3), side(70), side(20, { alpha: 0.1 })] } }), null, "behind us, too far, hardly there");
  assert.ok(near(junctionAhead({ road: { sides: [side(50), side(30)] } }), 42 - EGO_MIDDLE_M));
  const walk = (x0, over) => ({ kind: "crosswalk", alpha: 1, x0, x1: x0 + 4, y0: -5, y1: 5, ...over });
  assert.ok(near(junctionAhead({ road: { marks: [walk(20)] } }), 24 - EGO_MIDDLE_M), "a crosswalk alone");
  assert.ok(near(junctionAhead({ road: { marks: [walk(24), walk(44)], sides: [side(30)] } }), 48 - EGO_MIDDLE_M), "and the one behind the junction");
  assert.ok(near(junctionAhead({ road: { marks: [walk(4), walk(24)] } }), 28 - EGO_MIDDLE_M), "the farther one of two");
  for (const to of [[14, 28], [28, 14]]) assert.ok(near(junctionAhead({ road: { sides: to.map((v) => ({ alpha: 1, from: 6, at: (6 + v) / 2, to: v })) } }), 28 - EGO_MIDDLE_M), "the wider one of two side roads");
  assert.equal(junctionAhead({ road: { marks: [walk(-3), walk(50), walk(20, { alpha: 0.1 }), walk(20, { kind: "arrow" }), walk(20, { y0: 6, y1: 12 })] } }), null, "under us, too far, hardly there, something else, not on our way");
});
test("at a stop a crosswalk and the far kerb of a wide junction stay on the screen, on a road of any width", () => {
  for (const [w, h] of SCREENS) for (const width of [3.4, 10.2, 17]) for (const far of [24, 55]) {
    const vp = scene(w, h), base = viewBase(vp), tops = topPoses(base), auto = new AutoView();
    for (let i = 0; i < 900; i++) auto.update({ kph: 0, reverse: false, width, bend: 0, junction: far - EGO_MIDDLE_M, speed: 0 }, 1 / 60, tops);
    const sight = new Sight(base, auto.pose(base, tops)), y = sight.at(0, far).y;
    assert.ok(y > 0.05 * base.H && y > (vp.quiet?.top ?? 0) && sight.at(0, M.REAR_M).y <= base.low + 0.5, `${w}x${h}, ${width} m wide: ${far} m ahead at ${y}`);
  }
});
test("standing, the view does not move for what is on the screen anyway, or is gone for a moment, and never with a jerk", () => {
  for (const [w, h] of SCREENS) for (const reverse of [false, true]) {
    const base = viewBase(scene(w, h)), tops = topPoses(base), auto = new AutoView(), y = (x) => new Sight(base, auto.pose(base, tops)).at(0, x).y, run = (junction, seconds, each = () => {}) => { for (let i = 0; i < seconds * 30; i++) { auto.update({ kph: 0, reverse, width: 3.4, bend: 0, speed: 0, junction }, 1 / 30, tops); each(); } };
    run(null, 25); const alone = auto.pose(base, tops);
    run(8 - EGO_MIDDLE_M, 4);
    if (reverse || base.wide) for (const [k, v] of Object.entries(auto.pose(base, tops))) assert.ok(near(v, alone[k], k === "ln" ? 1e-3 : 0.02), `${w}x${h}: ${k} for a crosswalk near ahead`);
    if (reverse) continue;
    let was = y(8), step = 0, most = 0; const watch = () => { const now = y(8), by = now - was; most = Math.max(most, Math.abs(by - step)); step = by; was = now; };
    run(55 - EGO_MIDDLE_M, 8, watch); assert.ok(most < 0.004 * h, `${w}x${h}: from one frame to the next it goes ${most} px faster`);
    const far = y(55); for (const other of [8 - EGO_MIDDLE_M, null]) { run(other, 0.4); run(55 - EGO_MIDDLE_M, 0.1); }
    run(null, 0.4); run(8 - EGO_MIDDLE_M, 0.4);      // (neither of them for long enough)
    run(55 - EGO_MIDDLE_M, 0.1); assert.ok(near(y(55), far, 0.05), `${w}x${h}: gone for a moment`);
  }
});
test("a crosswalk far ahead that comes and goes does not keep the view from the one that is there all the time", () => {
  for (const [w, h] of SCREENS) {
    const run = (junction) => { const base = viewBase(scene(w, h)), tops = topPoses(base), auto = new AutoView(); let least = 9e9, most = -9e9;
      for (let i = 0; i < 12 * 60; i++) { auto.update({ kph: 0, reverse: false, width: 10.2, bend: 0, speed: 0, junction: junction(i / 60) }, 1 / 60, tops); if (i > 9 * 60) { const y = new Sight(base, auto.pose(base, tops)).at(0, 28).y; least = Math.min(least, y); most = Math.max(most, y); } }
      return [least, most]; };
    const near_ = 28 - EGO_MIDDLE_M, [y] = run((t) => (t < 2 ? null : near_)), [least, most] = run((t) => (t < 2 ? null : t % 0.6 < 0.3 ? near_ : 38 - EGO_MIDDLE_M));
    assert.ok(near(least, y, 0.5) && near(most, y, 0.5), `${w}x${h}: ${least} to ${most}, not ${y}`);
  }
});
test("a car is there as long as one of its corners is well on the screen, and gone where the road is", () => {
  for (const [w, h] of SCREENS) {
    const vp = scene(w, h), base = viewBase(vp), auto = drive(new AutoView(), 35, 5), sight = new Sight(base, auto.pose(base, topPoses(base))), share = (lateral, forward, heading = 0) => carShare(sight, vp, { lateral, heading }, forward, 4.7, 1.9);
    assert.equal(share(0, 12), 1, `${w}x${h}`); assert.equal(share(80, 5), 0); assert.equal(share(0, -60), 0);
    let was = 1, half = 0; for (let x = 0; x < 40; x += 0.05) { const now = share(x, 1), left = sight.at(x - 0.95, 1 + 4.7).x; if (now < 1) assert.ok(left > vp.right - vp.fade - 1, `${w}x${h}: ${now} at ${left}`); assert.ok(now <= was + 1e-9 && was - now < 0.35); half += now > 0 && now < 1; was = now; }
    assert.ok(half > 0 && was === 0, `${w}x${h}: and little by little`);
  }
  // the one that the blind spot's lamp tells of, on a tall screen
  const vp = scene(390, 844), base = viewBase(vp), auto = new AutoView(); for (let i = 0; i < 150; i++) auto.update({ kph: 35, reverse: false, width: 10.2, bend: 0, speed: 9.7, junction: null }, 1 / 30, topPoses(base));
  assert.equal(carShare(new Sight(base, auto.pose(base, topPoses(base))), vp, { lateral: 3.4 }, -4, 4.7, 1.9), 1);
});
test("a card that comes or goes while the view moves does not make it jump; what is on the screen of a plain stop does not move it", () => {
  for (const [w, h] of [[1170, 540], [768, 1024]]) {
    const view = (cards) => { const base = viewBase(ffsdLayout(w, h, { cards }).scene); return [base, topPoses(base)]; }, auto = new AutoView(); let [base, tops] = view(1), was = 0, most = 0;
    const run = (junction, seconds) => { for (let i = 0; i < seconds * 60; i++) { auto.update({ kph: 0, reverse: false, width: 10.2, bend: 0, speed: 0, junction }, 1 / 60, tops); const now = new Sight(base, auto.pose(base, tops)).at(0, 8).y; if (was) most = Math.max(most, Math.abs(now - was)); was = now; } };
    run(8 - EGO_MIDDLE_M, 5); run(55 - EGO_MIDDLE_M, 1); [base, tops] = view(2); run(55 - EGO_MIDDLE_M, 4);
    assert.ok(most < 0.012 * h, `${w}x${h}: ${most} px in one frame`);
  }
  const base = viewBase(scene(390, 844)), tops = topPoses(base); let far = 5; while (new Sight(base, tops.stop).at(0, EGO_MIDDLE_M + far).y / base.H >= 0.2) far += 0.1;
  assert.equal(tops.reach(far - 0.2), 0); assert.ok(tops.reach(far + 0.1) > 0 && tops.reach(far + 0.1) < 0.1, "and from there on little by little");
});
test("our car stays above what is written at the bottom on a road of any width, standing or not", () => {
  for (const [w, h] of [...SCREENS, [640, 640], [1024, 600]]) for (const width of [3.4, 7, 17]) for (const kph of [0, 20, 110]) {
    const base = viewBase(scene(w, h)), auto = new AutoView();
    for (let i = 0; i < 900; i++) auto.update({ kph, reverse: false, width, bend: 0, speed: kph / 3.6 }, 1 / 60);
    assert.ok(new Sight(base, auto.pose(base, topPoses(base))).at(0, M.REAR_M).y <= base.low + 0.5, `${w}x${h}, ${width} m, ${kph} km/h`);
  }
});
test("turned round after fingers took it as far away as it goes, it is as far away as this screen lets it, and does not jump at the next touch", () => {
  const camera = new Camera(), now = { kph: 0, reverse: false, width: 10.5, bend: 0, speed: 0 }; let t = 0;
  const on = (vp, n) => { for (let i = 0; i < n; i++) camera.update(vp, now, (t += 1 / 60)); return camera.sight().dist; }, wide = scene(844, 390), upright = scene(390, 844);
  on(wide, 200); camera.grab(); camera.zoom(1e-3); camera.let(); on(wide, 5);
  const turned = on(upright, 5); camera.grab(); camera.zoom(1.001); assert.ok(near(on(upright, 1) / turned, 1, 0.01), `${turned}`);
  camera.zoom(1e-3); assert.ok(near(on(upright, 1) / turned, 1, 0.01));
});

const drive = (auto, kph, seconds, over = {}, dt = 1 / 60) => { for (let i = 0; i < Math.round(seconds / dt); i++) auto.update({ kph, reverse: false, width: 10.5, bend: 0, ...over }, dt); return auto; };

test("the first speed decides where it starts, without a move", () => {
  for (const [kph, reverse, state, top] of [[60, false, "drive", 0], [0, false, "stop", 1], [3, true, "reverse", 1]]) {
    const auto = drive(new AutoView(), kph, 1 / 60, { reverse });
    assert.deepEqual([auto.state, auto.top.value], [state, top]);
  }
});

test("it goes up after 1.5 s of standing, and back behind us 0.4 s after we drive off", () => {
  const auto = drive(new AutoView(), 50, 5);
  assert.equal(drive(auto, 0, 1.4).state, "drive");
  assert.equal(drive(auto, 0, 0.2).state, "stop");
  assert.ok(drive(auto, 0, 1.9).top.value >= 0.945, "95 % there within 2 s");
  drive(auto, 0, 3);
  assert.equal(drive(auto, 5, 0.3).state, "stop");
  assert.equal(drive(auto, 5, 0.2).state, "drive");
  assert.ok(drive(auto, 20, 1.75).top.value <= 0.055, "and back within 1.8 s");
});

test("creeping along in a queue does not make it swing: a view stays 3 s, unless we really drive off", () => {
  const auto = drive(new AutoView(), 30, 5);
  drive(auto, 0, 1.7); assert.equal(auto.state, "stop");
  assert.equal(drive(auto, 5, 1).state, "stop", "3 s are not over yet");
  assert.equal(drive(auto, 0, 1).state, "stop");
  const quick = drive(drive(new AutoView(), 30, 5), 0, 1.7);
  assert.equal(drive(quick, 12, 0.5).state, "drive", "over 8 km/h it follows at once");
  let changes = 0, last = auto.state;
  for (let i = 0; i < 40; i++) { drive(auto, i % 2 ? 0 : 2, 1); if (auto.state !== last) { changes++; last = auto.state; } }
  assert.equal(changes, 0, "below 3 km/h it stays above us");
});

test("reverse shows the road behind us after 0.3 s, and the speed decides again when the gear is left", () => {
  const auto = drive(new AutoView(), 0, 5);
  assert.equal(drive(auto, 0, 0.2, { reverse: true }).state, "stop");
  assert.equal(drive(auto, 4, 0.2, { reverse: true }).state, "reverse");
  drive(auto, 4, 4, { reverse: true }); assert.ok(auto.reverse.value > 0.99);
  assert.equal(drive(auto, 0, 0.4).state, "stop");
  drive(auto, 5, 1, { reverse: true }); assert.equal(drive(auto, 9, 0.4).state, "drive");
});

test("faster and on a wider road it stands further away, within its limits; the width counts once it has held 2 s", () => {
  assert.equal(driveZoom(55, 10.5), 1);
  const zooms = [0, 20, 40, 60, 80, 110].map((kph) => driveZoom(kph, 10.5));
  assert.ok(zooms.every((z, i) => !i || z > zooms[i - 1]) && zooms[0] >= ZOOM.auto[0] && driveZoom(140, 21) <= ZOOM.auto[1]);
  assert.ok(driveZoom(55, 3.5) < driveZoom(55, 10.5) && driveZoom(55, 10.5) < driveZoom(55, 17.5));
  const auto = drive(new AutoView(), 55, 3);
  drive(auto, 55, 1.5, { width: 17 }); assert.equal(auto.width, 10.5);
  drive(auto, 55, 1, { width: 17 }); assert.equal(auto.width, 17);
  drive(auto, 55, 1, { width: null }); assert.equal(auto.width, 17, "not known: as it was");
  const size = (kph) => { const base = viewBase(scene()), a = drive(new AutoView(), kph, 0.1); return new Sight(base, a.pose(base, topPoses(base))).at(0, EGO_MIDDLE_M).k; };
  assert.ok(size(30) > size(55) && size(55) > size(110) * 1.05, "our car gets smaller with speed");
});

test("the width is that of the lanes our way, or else from one end of the road to the other", () => {
  const rim = (dist, glow) => ({ dist, glow }), lines = (l, r) => ({ width: 3.5, at: (value) => value, rims: [rim(8, l), rim(6, r)] });
  assert.equal(roadWidth({ road: { strip: { now: { count: 3 } }, lines: lines(1, 1) } }), 10.5);
  assert.equal(roadWidth({ road: { strip: null, lines: lines(1, 1) } }), 14);
  assert.equal(roadWidth({ road: { strip: null, lines: lines(1, 0) } }), null, "an end nobody sees");
  assert.equal(roadWidth({ road: null }), null);
});

/** A way that bends evenly with this radius (m; to the right, less than 0 to the left), so many metres of it. */
const bend = (radius, long = 40) => Array.from({ length: Math.round(long) + 1 }, (_, i) => [Math.abs(radius) * Math.sin(i / Math.abs(radius)), radius * (1 - Math.cos(i / Math.abs(radius)))]);
test("how far it turns with the curve ahead: 1.7 times the way 6 to 14 m on, less 4 degrees, up to 36", () => {
  const says = (v, radius) => { const s = Math.min(14, Math.max(6, 1.6 * v)); return Math.max(0, Math.min(40, 1.7 * s / radius / 2 / RAD) - 4); };       // (seen from where it begins a bow of s metres lies half as far round as it runs then)
  for (const [v, radius] of [[2, 30], [5, 12], [8, 40], [12, 60], [20, 25], [15, 400]]) for (const side of [-1, 1]) assert.ok(near(curveAhead(bend(side * radius), v) / RAD, side * says(v, radius), 0.05), `${v} m/s, ${side * radius} m: ${curveAhead(bend(side * radius), v) / RAD}`);
  assert.equal(curveAhead(bend(400), 15), 0);
  assert.ok(near(curveAhead(bend(12, 5), 8) / RAD, 1.7 * 5 / 12 / 2 / RAD - 4, 0.1), "no further on than it goes");
  for (const none of [bend(12, 3), [], [[0, 0]], undefined]) assert.equal(curveAhead(none, 8), 0);
});

test("a lane change turns it no more than the road does; a turn into another road is one", () => {
  const over = (u) => 3.4 * u * u * (3 - 2 * u);
  for (const [v, long] of [[8, 3.5], [12, 4], [5, 4]]) for (const side of [-1, 1]) for (let t = -0.5; t < long; t += 0.1) {
    const at = (s) => Math.max(0, Math.min(1, (t + s / v) / long)), u = at(0), lean = 3.4 * 6 * u * (1 - u) / long / v, c = Math.cos(lean), n = Math.sin(lean);
    const way = Array.from({ length: 60 }, (_, s) => { const y = over(at(s)) - over(u); return [s * c + y * n, side * (y * c - s * n)]; });
    assert.equal(Math.abs(curveAhead(way, v, true)), 0, `${v} m/s, ${t.toFixed(1)} s`);
  }
  for (const side of [-1, 1]) { const way = bend(side * 12, 30); assert.equal(curveAhead(way, 6, true), curveAhead(way, 6)); assert.ok(curveAhead(way, 6) * side > 0.3); }
});

test("in a curve the eye goes around our car to its outside: the back of the car stays where it is on the screen", () => {
  for (const [w, h] of SCREENS) for (const side of [-1, 1]) {
    const base = viewBase(scene(w, h)), tops = topPoses(base), auto = new AutoView(), rear = () => new Sight(base, auto.pose(base, tops)).at(0, M.REAR_M);
    const run = (now, seconds) => { for (let i = 0; i < seconds * 60; i++) auto.update({ kph: 25, reverse: false, width: 10.5, bend: 0, speed: 7, ...now }, 1 / 60); };
    run({}, 1);
    const before = rear(), eye = new Sight(base, auto.pose(base, tops)).eye;
    run({ curve: side * 0.5 }, 0.7); const part = auto.pose(base, tops).yaw; assert.ok(near(part, side * 0.5 * (1 - Math.exp(-1)), 0.005), `${part} after 0.7 s`);
    let now = rear(); assert.ok(near(now.x, before.x, 1e-6) && near(now.y, before.y, 1e-6) && near(now.k, before.k, 1e-6));
    run({ curve: side * 0.5 }, 5); now = rear(); assert.ok(near(now.x, before.x, 1e-6) && near(now.y, before.y, 1e-6));
    const sight = new Sight(base, auto.pose(base, tops)); assert.ok(near(sight.yaw, side * 0.5, 0.005) && (sight.eye[0] - eye[0]) * side < -2, `the eye went ${sight.eye[0] - eye[0]} m`);
    run({ curve: 0 }, 5); assert.ok(near(auto.pose(base, tops).yaw, 0, 0.001));
  }
});

test("slower than 5 mph it stays as far round as it is, and goes back when we stand; from above, with less motion and where fingers put it there is none of it", () => {
  const base = viewBase(scene()), tops = topPoses(base), auto = new AutoView(), run = (now, seconds, one = auto) => { for (let i = 0; i < seconds * 60; i++) one.update({ kph: now.speed * 3.6, reverse: false, width: 10.5, bend: 0, ...now }, 1 / 60); return one.curve; };
  assert.ok(near(run({ speed: 7, curve: 0.4 }, 6), 0.4, 0.001)); assert.ok(near(run({ speed: 2, curve: 0 }, 4), 0.4, 0.001), "held");
  const half = new AutoView(); run({ speed: 7, curve: 0 }, 1, half); run({ speed: 3.355, curve: 0.4 }, 0.7, half); assert.ok(near(half.curve, 0.4 * (1 - Math.exp(-0.5)), 0.004), `half as fast between: ${half.curve}`);
  assert.ok(run({ speed: 0, curve: 0.4 }, 0.7) > 0.399); assert.ok(run({ speed: 0, curve: 0.4 }, 5) < 0.002, "we stand");
  assert.ok(near(run({ speed: 7, curve: 0.4 }, 9), 0.4, 0.001)); auto.top.jump(1); assert.equal(auto.pose(base, tops).yaw, 0);
  assert.equal(run({ speed: 7, curve: 0.4, reduced: true }, 3, new AutoView()), 0);
  assert.equal(run({ speed: 7, curve: 0.4 }, 1 / 60, new AutoView()), 0.4, "it begins there");
  const vp = scene(), camera = new Camera(); let t = 0; const go = (curve, seconds) => { let pose; for (let i = 0; i < seconds * 60; i++) pose = camera.update(vp, { kph: 40, speed: 11, reverse: false, width: 10.5, bend: 0, curve }, t += 1 / 60); return pose; };
  go(0, 1); camera.grab(); const held = go(0, 0.1).yaw; assert.ok(near(go(0.5, 4).yaw, held, 1e-9)); camera.let(); camera.release(); assert.ok(near(go(0.5, 3).yaw, 0.5, 0.02));
});

test("without data it stays as it is; the time between frames changes nothing; it never looks past straight down", () => {
  const auto = drive(new AutoView(), 80, 5), base = viewBase(scene()), tops = topPoses(base), was = auto.pose(base, tops);
  assert.deepEqual(drive(auto, NaN, 5).pose(base, tops), was);
  const pose = (dt) => { const a = drive(new AutoView(), 50, 3, {}, dt); drive(a, 0, 3, {}, dt); return a.pose(base, tops); };
  const fine = pose(1 / 120), coarse = pose(1 / 10);
  for (const k of Object.keys(fine)) assert.ok(near(fine[k], coarse[k], 0.02 * Math.max(1, Math.abs(fine[k]))), `${k}: ${fine[k]} ${coarse[k]}`);
  const still = drive(drive(new AutoView(), 50, 3), 0, 60).pose(base, tops);
  assert.ok(still.pitch <= 89 * RAD);
  let last = 0;
  const up = drive(new AutoView(), 50, 3);
  for (let i = 0; i < 300; i++) { drive(up, 0, 1 / 60); assert.ok(up.top.value >= last - 1e-9 && up.top.value <= 1 + 1e-9, "never past its goal"); last = up.top.value; }
});

// ---------- by hand ----------
/** A camera on the way, with someone's fingers. */
class Hands {
  constructor(kph = 60, reduced = false) {
    this.t = 100; this.kph = kph; this.reduced = reduced; this.vp = scene(); this.camera = new Camera(); this.listeners = {}; this.stopped = 0; this.prevented = 0; this.run(0.5);
    const view = { addEventListener: (name, call) => { this.listeners[name] = call; }, removeEventListener: (name) => { delete this.listeners[name]; }, setPointerCapture() {} };
    this.off = followFingers(view, { camera: this.camera, active: () => true, scale: () => 1, clock: () => this.t * 1000 });
  }
  run(seconds) { for (let i = 0; i < Math.round(seconds * 60); i++) { this.t += 1 / 60; this.pose = this.camera.update(this.vp, { kph: this.kph, reverse: false, width: 10.5, bend: 0, reduced: this.reduced }, this.t); } return this.pose; }
  send(type, id, x, y, over = {}) { this.listeners[type]?.({ type, pointerId: id, clientX: x, clientY: y, pointerType: "touch", button: 0, target: null, stopPropagation: () => { this.stopped++; }, preventDefault: () => { this.prevented++; }, ...over }); }
  drag(x, y, over = {}, hold = 0.2) {
    this.send("pointerdown", 1, 500, 300, over);
    for (let i = 1; i <= 10; i++) { this.run(1 / 60); this.send("pointermove", 1, 500 + x * i / 10, 300 + y * i / 10, over); }
    this.run(hold); this.send("pointerup", 1, 500 + x, 300 + y, over);
  }
  tap(x = 500, y = 300) { this.send("pointerdown", 1, x, y); this.run(0.05); this.send("pointerup", 1, x, y); }
  /** Two fingers from `a` pixels apart to `b`, turning by `turn` rad and going (dx, dy). */
  two(a, b, turn = 0, dx = 0, dy = 0) {
    const at = (f) => { const d = (a + (b - a) * f) / 2, w = turn * f, x = 500 + dx * f, y = 300 + dy * f; return [[x - d * Math.cos(w), y - d * Math.sin(w)], [x + d * Math.cos(w), y + d * Math.sin(w)]]; };
    const [p, q] = at(0);
    this.send("pointerdown", 1, ...p); this.send("pointerdown", 2, ...q);
    for (let i = 1; i <= 40; i++) { this.run(1 / 60); const [r, s] = at(i / 40); this.send("pointermove", 1, ...r); this.send("pointermove", 2, ...s); }
    this.run(0.2); this.send("pointerup", 1, 0, 0); this.send("pointerup", 2, 0, 0);
  }
}

test("one finger turns all the way around our car, and between 5 and 89 degrees up and down", () => {
  const h = new Hands(), was = h.pose;
  h.drag(120, 0); assert.ok(h.pose.yaw > was.yaw + 0.3 && near(h.run(1 / 60).pitch, was.pitch, 0.02));
  h.drag(1500, 0); assert.ok(h.run(1 / 60).yaw > 2 * Math.PI, "no end to it");
  h.drag(0, 900); assert.ok(near(h.run(1 / 60).pitch, HAND.pitch[1]));
  h.drag(0, -1500); assert.ok(near(h.run(1 / 60).pitch, HAND.pitch[0]));
});

test("two fingers zoom from 0.35 of its distance to as far away as before, turn, and move at most 60 m along and 30 m across", () => {
  const h = new Hands(), was = h.pose;
  h.two(100, 200); assert.ok(near(h.run(1 / 60).ln, was.ln - Math.log(2), 0.12) && near(h.pose.yaw, was.yaw, 1e-3), `${h.pose.ln}`);
  h.two(60, 900); assert.ok(near(Math.exp(h.run(1 / 60).ln), ZOOM.hand[0]));
  h.two(900, 40); h.two(900, 40); assert.ok(near(Math.exp(h.run(1 / 60).ln), ZOOM.hand[1] * h.camera.base.closer));
  const yaw = h.pose.yaw; h.two(300, 300, 1); assert.ok(near(Math.abs(h.run(1 / 60).yaw - yaw), 0.85, 0.12), `${h.pose.yaw - yaw}`);
  for (let i = 0; i < 12; i++) h.two(300, 300, 0, 600, 900);
  assert.ok(Math.abs(h.pose.ahead) <= HAND.ahead && Math.abs(h.pose.side) <= HAND.side && Math.max(Math.abs(h.pose.ahead) / HAND.ahead, Math.abs(h.pose.side) / HAND.side) > 0.99);
});

test("the mouse: dragging turns, with the right button or Shift moves, the wheel zooms and the page does not scroll", () => {
  const h = new Hands(), mouse = { pointerType: "mouse" }, was = h.pose;
  h.drag(100, 0, mouse); assert.ok(h.pose.yaw > 0.3);
  const yaw = h.pose.yaw; h.drag(0, 80, { ...mouse, button: 2 }); assert.ok(h.pose.yaw === yaw && (Math.abs(h.pose.ahead) > 0.5));
  const at = h.pose.ahead; h.drag(0, 80, { ...mouse, shiftKey: true }); assert.ok(h.pose.ahead !== at && h.pose.yaw === yaw);
  h.send("wheel", 0, 0, 0, { deltaY: -200, deltaMode: 0 }); assert.equal(h.prevented, 1); assert.ok(h.run(1).ln < was.ln - 0.2);
});

test("under 8 pixels it is no drag, on a button it is not for the camera, and once let go it slides on a little and stops", () => {
  const h = new Hands();
  h.drag(7, 0); assert.ok(!h.camera.touched);
  h.send("pointerdown", 1, 500, 300, { target: { closest: () => ({}) } }); h.send("pointermove", 1, 700, 300); assert.ok(!h.camera.touched);
  h.drag(200, 0, {}, 0); const left = h.pose.yaw, on = h.run(0.5).yaw; assert.ok(on > left + 0.05, "slides on");
  const end = h.run(1.5).yaw; assert.equal(h.run(0.5).yaw, end, "and stops");
  const calm = new Hands(60, true); calm.drag(200, 0, {}, 0); const y = calm.run(1 / 60).yaw; assert.equal(calm.run(0.5).yaw, y, "not when less motion is wanted");
});

test("two taps go back to the camera that moves by itself; one tap does nothing to it", () => {
  const h = new Hands(), own = h.pose;
  h.drag(200, 60); h.run(1); assert.ok(h.camera.touched);
  h.tap(); h.run(0.6); assert.ok(h.camera.touched);
  h.tap(); h.run(0.1); h.tap(); assert.ok(!h.camera.touched);
  const back = h.run(HAND.homeNow + 0.05);
  for (const k of Object.keys(own)) assert.ok(near(back[k], own[k], 1e-3), k);
  h.off(); assert.deepEqual(Object.keys(h.listeners), []);
});

test("on the way it goes back by itself after 10 s; at a stop it stays, and counts from when we drive off", () => {
  const h = new Hands(60); h.drag(200, 0); h.run(9.5); assert.ok(h.camera.touched);
  h.run(0.7); assert.ok(!h.camera.touched && Math.abs(h.pose.yaw) > 0.2, "not all at once");
  assert.ok(near(h.run(HAND.home).yaw, 0, 1e-3));
  const s = new Hands(0); s.drag(200, 0); s.run(60); assert.ok(s.camera.touched, "standing");
  s.kph = 20; s.run(9.5); assert.ok(s.camera.touched); s.run(0.8); assert.ok(!s.camera.touched);
  const f = new Hands(60); f.send("pointerdown", 1, 500, 300); f.run(0.1); f.send("pointermove", 1, 560, 300); f.send("pointermove", 1, 600, 300); f.run(15); assert.ok(f.camera.touched, "a finger that rests on it holds it");
});

// ---------- vehicles ----------
/** How much of the road (all) or of a car a place on the screen shows, by the shader's own words. low: down to where there are words. */
function shown(code, vp, sight, card = null, all = true, low = vp.quiet.y) {
  const body = (name) => code.match(new RegExp(`float ${name}\\([^)]*\\) \\{([^}]*)\\}`))[1], q = vp.quiet, vec = (x, y, z, w) => ({ x, y, z, w });
  const run = new Function("p", "u", `const { uSide, uQuiet, uTop, uCard, uHush, uCardShow } = u, { min, max } = Math, clamp = (v, a, b) => min(max(v, a), b), soft = (t) => { ${body("soft")} }; const words = () => { ${body("words").replace(/vec2 p = [^;]*; float s/, "const s")} }; ${all ? body("sides").replace(/vec2 p = [^;]*;/, "") : "return words();"}`);
  const u = { uSide: vec(vp.left, vp.right, vp.fade), uQuiet: vec(q.x, -low, q.soft), uTop: vec(-q.top, -q.from), uHush: hushed(sight), uCard: card ? vec(card.x, card.x + card.w, -card.y - card.h, -card.y) : vec(0, 0, 0, 0), uCardShow: card ? 1 : 0 };
  return (x, y) => run({ x, y: -y }, u);
}
test("the road and the cars go only where the words are: what is under them and under the next turn's card, but nothing beside or below them", () => {
  const code = readFileSync(new URL("../src/features/drive/contents/traverse_live/ffsd_road3d.js", import.meta.url), "utf8"), clay = code.slice(code.indexOf("const CLAY = "), code.indexOf("const EGO_VERTEX"));
  assert.match(clay, /uOpacity \* words\(\)/, "each pixel of a car");
  for (const [w, h] of SCREENS) for (const kph of [0, 40]) {
    const vp = scene(w, h), q = vp.quiet, base = viewBase(vp), auto = drive(new AutoView(), kph, 5), sight = new Sight(base, auto.pose(base, topPoses(base)));
    const card = { x: q.x - 20, y: q.top + 10, w: 130, h: Math.max(50, q.from - q.top) }, right = vp.right - vp.fade - 1, plain = shown(code, vp, sight), at = shown(code, vp, sight, card), name = `${w}x${h}, ${kph} km/h`;
    assert.ok(plain(q.x - 1, (q.top + q.y) / 2 + 1) <= 0.1, `${name}: under the words`);
    assert.ok(plain(Math.max(q.x, vp.left + vp.fade + 1), Math.max(q.y + q.soft, q.from) + 1) > 0.99, `${name}: below them`);
    for (const [x, y] of [[card.x + card.w - 1, card.y + card.h - 1], [card.x + card.w / 2, card.y + card.h - 1]]) assert.ok(at(x, y) <= 0.1, `${name}: under the card, ${at(x, y)}`);
    for (const [x, y] of [[right, card.y + card.h - 1], [card.x + card.w - 1, Math.max(q.y, card.y + card.h) + q.soft + 1]]) assert.ok(near(at(x, y), plain(x, y)), `${name}: beside or below the card`);
    // a car: whole at the screen's sides, over the card, and where nothing is written any more
    const car = shown(code, vp, sight, { ...card, y: q.y + 100 }, false, q.top + 60); assert.ok(car(q.x - 1, q.top + 50) <= 0.1 && car(card.x + 60, q.y + 100 + card.h / 2) <= 0.1, `${name}: a car under them`);
    for (const [x, y] of [[vp.right - 1, q.y + 20], [q.x - 1, q.top + 60 + q.soft + 1], [card.x + 60, q.y + 100 - q.soft / 2 - 1]]) assert.ok(car(x, y) > 0.99, `${name}: a car at ${x}, ${y}: ${car(x, y)}`);
  }
});
test("the vehicles' files: our Traverse and our Bolt with their lamps, four kinds of clay ones, all inside their size", () => {
  const open = (name) => { const b = readFileSync(new URL(`../assets/pretty/${name}_mesh.bin`, import.meta.url)); return readMesh(b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength)); };
  for (const [name, own] of [["ego_traverse", true], ["ego_bolt", true], ["ego_elantra", true], ["clay_car"], ["clay_truck"], ["clay_moto"], ["clay_ped"]]) {
    const m = open(name), half = [m.length / 2, m.width / 2 * 1.35, m.height];
    assert.equal(!!m.skin, !!own); assert.equal(!!m.over, !!own, "only ours has lamps that light up");
    for (const part of [m.body, m.over]) {
      if (!part) continue;
      const count = part.position.length / 4;
      assert.ok(count > 20 && part.index.length % 3 === 0 && part.index.every((v) => v < count), name);
      if (own) assert.ok(part.uv.length === 2 * count && part.normal.length === 4 * count && part.shine.length === count && part.lamp.length === count);
      for (let i = 0; i < count; i += 7) {
        const [x, y, z] = [0, 1, 2].map((k) => part.position[i * 4 + k] * m.scale);
        assert.ok(Math.abs(x) < half[0] + 0.05 && Math.abs(y) < half[1] + 0.05 && z > -0.05 && z < half[2] + 0.05, `${name} ${x} ${y} ${z}`);
      }
    }
  }
  assert.equal(open("clay_car").wheels.length, 0);
  for (const [name, more] of [["ego_traverse", []], ["ego_bolt", [LAMPS.tail, LAMPS.reverse]], ["ego_elantra", [LAMPS.tail, LAMPS.reverse, LAMPS.turnLeft, LAMPS.turnRight]]]) {
    const ego = open(name);
    assert.ok(ego.lamps.left[1] > 0.4 && ego.lamps.right[1] < -0.4 && ego.lamps.left[0] < -1.8 && ego.lamps.brake[2] > 1, "left is left, at the back");
    assert.ok([LAMPS.left, LAMPS.right, LAMPS.brake, LAMPS.head, ...more].every((lamp) => ego.over.lamp.includes(lamp)) && ego.body.lamp.every((lamp) => !lamp));
    for (const name of [ego.skin, ego.glow]) assert.ok(readFileSync(new URL(`../assets/pretty/${name}`, import.meta.url)).length > 1e4, `${name} is there`);
    assert.equal(ego.wheels.length, 3); assert.equal(ego.quick.length, 3);
    for (const wheel of ego.wheels) {
      assert.ok(wheel.radius > 0.3 && wheel.radius < 0.45 && wheel.lamp.every((lamp) => !lamp));
      for (let i = 0; i < wheel.count; i += 7) assert.ok(Math.hypot(wheel.position[i * 4] - wheel.hub[0], wheel.position[i * 4 + 2] - wheel.hub[2]) * ego.scale < wheel.radius + 0.01, "round about its hub");
    }
  }
  assert.throws(() => readMesh(new ArrayBuffer(16)), /not a vehicle mesh/);
});
test("every face of our car is seen from outside, its right wheels too: the 3D road draws no others", () => {
  for (const name of ["ego_traverse", "ego_bolt", "ego_elantra"]) {
    const b = readFileSync(new URL(`../assets/pretty/${name}_mesh.bin`, import.meta.url)), m = readMesh(b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength));
    for (const part of [m.body, ...m.wheels]) {
      const at = (i) => [0, 1, 2].map((k) => part.position[i * 4 + k]), sides = { left: [0, 0], right: [0, 0] };
      for (let i = 0; i < part.index.length; i += 3) {
        const c = [0, 1, 2].map((k) => part.index[i + k]), [p, q, r] = c.map(at), u = q.map((v, k) => v - p[k]), w = r.map((v, k) => v - p[k]);
        const face = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]];
        const side = sides[p[1] + q[1] + r[1] > 0 ? "left" : "right"];
        side[0] += 1; side[1] += face.reduce((sum, v, k) => sum + v * c.reduce((all, j) => all + part.normal[j * 4 + k], 0), 0) > 0;
      }
      for (const [all, out] of Object.values(sides)) assert.ok(!all || out > 0.98 * all, `${name}: ${out} of ${all}`);
    }
  }
});
test("wheels turn as far as the car drives, blur when it is fast, and never seem to turn back", () => {
  let roll = rolled(undefined, 2, 0.05, 0.4); assert.ok(near(roll.angle, 0.25, 1e-9) && roll.blur === 0);
  assert.ok(near(rolled(roll, -2, 0.05, 0.4).angle, 0, 1e-9));
  for (const speed of [3, 5, 30]) { const next = rolled(roll, speed, 0.05, 0.4), turn = (next.angle - roll.angle + 2 * Math.PI) % (2 * Math.PI); assert.ok(turn > 0 && turn < 0.45); roll = next; }
  assert.equal(roll.blur, 1);
});

// ---------- without WebGL ----------
test("where the 3D road cannot be had HLV mode draws it flat", async () => {
  const quiet = { warn() {} }, target = { console: quiet, document: { createElement: () => ({ remove() {} }), head: { appendChild: (script) => setTimeout(() => script.onerror(), 0) } } };
  assert.equal(await loadFfsdRoad3d(target), null);
  assert.equal(await loadFfsdRoad3d({ CarrotTraverseFfsd3d: { createRoad: "it" } }), "it");
  const r = Object.create(FfsdRenderer.prototype), failed = [];
  Object.assign(r, { layout: { scene: scene(), scale: 1 }, dpr: 1, camera: new Camera(), no3d: (e) => { failed.push(e.message); r.road3d = null; } });
  const view = { now: 1, leftEdge: [], rightEdge: [], lanes: [], road: null, signals: null };
  assert.equal(r.drawRoad3d(view, { speedKph: 50 }, {}), false, "none was made");
  r.road3d = { draw: () => false }; assert.equal(r.drawRoad3d(view, { speedKph: 50 }, {}), false, "lost for now"); assert.equal(r.sight, null);
  r.road3d = { draw: () => { throw new Error("shaders do not work here"); } };
  assert.equal(r.drawRoad3d(view, { speedKph: 50 }, {}), false); assert.deepEqual([failed, r.road3d], [["shaders do not work here"], null]);
  r.road3d = { draw: () => true }; assert.equal(r.drawRoad3d(view, { speedKph: 50 }, {}), true); assert.ok(r.sight instanceof Sight);
  // where the next turn's card was drawn last goes along with it, and comes and goes in 0.3 s
  const cards = [], turn = { x: 140, y: 40, w: 90, h: 50 }; r.road3d = { draw: ({ card }) => cards.push({ ...card }) }; r.card = null;
  for (const [now, before] of [[1.1, {}], [1.2, { turn }], [1.5, { turn }], [1.65, {}], [2, {}]]) { r.before = before; r.drawRoad3d({ ...view, now }, { speedKph: 50 }, {}); }
  cards.forEach(({ show, x, w }, i) => { assert.ok(near(show, [0, 1 / 3, 1, 0.5, 0][i], 1e-9), `${i}: ${show}`); if (i) assert.deepEqual([x, w], [140, 90]); });
});
