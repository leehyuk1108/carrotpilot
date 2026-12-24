import assert from "node:assert/strict";
import test from "node:test";

import { clipShareWindow, scenePlace, sharedRange, sheetRunsOn } from "../src/features/logs/share_clip.js";

test("the window centers on where the viewer stopped, in whole seconds", () => {
  assert.deepEqual(clipShareWindow({ center: 20.5, length: 20, segmentLength: 60, hasNext: false }),
    { start: 11, end: 31, maxEnd: 60, segmentLength: 60, lengthKnown: true });
});

test("the window stays inside the segment when there is no next one", () => {
  const w = clipShareWindow({ center: 58, length: 20, segmentLength: 60, hasNext: false });
  assert.equal(w.start, 40);
  assert.equal(w.end, 60);
  assert.deepEqual(clipShareWindow({ center: 1, length: 30, segmentLength: 60, hasNext: false }).start, 0);
});

test("the window may run on into a following segment but always starts inside this one", () => {
  const w = clipShareWindow({ center: 58, length: 20, segmentLength: 60, hasNext: true });
  assert.deepEqual([w.start, w.end, w.maxEnd], [48, 68, 120]);
  const late = clipShareWindow({ center: 80, length: 10, segmentLength: 60, hasNext: true });
  assert.ok(late.start <= 59 && late.end - late.start === 10);
});

test("a short last segment ends the range where its video ends", () => {
  // 70 s into a drive whose second and last segment is 15 s long: up to 75 s, not 100
  const w = clipShareWindow({ center: 70, length: 60, segmentLength: 60, hasNext: true, nextLength: 15 });
  assert.deepEqual([w.start, w.end, w.maxEnd], [15, 75, 75]);
});

test("a short share stays around the moment on screen, in the segment that holds it", () => {
  const known = { segmentLength: 59.95, hasNext: true, nextLength: 60 };
  const late = clipShareWindow({ center: 115, length: 10, ...known });
  assert.ok(late.start <= 115 && late.end >= 115 && late.end <= late.maxEnd);
  const names = { segment: "r--4", nextSegment: "r--5", nextLength: 60 };
  const asked = sharedRange({ range: late, ...names });
  assert.equal(asked.segment, "r--5");
  assert.ok(Math.abs(asked.start - (late.start - 59.95)) < 1e-9 && Math.abs(asked.end - asked.start - 10) < 1e-9);
  assert.equal(asked.segmentLength, 60);
  const across = clipShareWindow({ center: 60, length: 20, ...known });
  assert.deepEqual(sharedRange({ range: across, ...names }), { segment: "r--4", start: 50, end: 70, segmentLength: 59.95 });
  // a start on the very boundary belongs to the next segment
  assert.deepEqual(sharedRange({ range: { ...across, start: 60, end: 80 }, ...names }).segment, "r--5");
  const unknown = clipShareWindow({ center: 20, length: 20, segmentLength: Number.NaN, hasNext: false });
  assert.equal(sharedRange({ range: unknown, segment: "r--4", nextSegment: "", nextLength: 0 }).segmentLength, null);
});

test("a share always holds the minute on screen", () => {
  assert.deepEqual(scenePlace(["a", "b"], [60, 59], "b"), { segment: "a", duration: 60, nextSegment: "b", nextDuration: 59 });
  assert.equal(scenePlace(["a", "b"], [60, 0], "b"), null);
  assert.deepEqual(scenePlace(["a", "b"], [60, 0], "a"), { segment: "a", duration: 60, nextSegment: "", nextDuration: 0 });
  assert.deepEqual(scenePlace(["a", "b"], [0, 59], "b"), { segment: "b", duration: 59, nextSegment: "", nextDuration: 0 });
  assert.deepEqual(scenePlace(["a"], [60], "a"), { segment: "a", duration: 60, nextSegment: "", nextDuration: 0 });
});

test("a short segment limits the length", () => {
  const w = clipShareWindow({ center: 5, length: 60, segmentLength: 12.4, hasNext: false });
  assert.equal(w.start, 0);
  assert.ok(Math.abs(w.end - 12.4) < 1e-9);
});

test("an unknown duration falls back to a full minute, marked as not known", () => {
  const w = clipShareWindow({ center: 30, length: 60, segmentLength: Number.NaN, hasNext: false });
  assert.equal(w.end, 60);
  assert.equal(w.lengthKnown, false);   // the share request then leaves the boundary to the comma
});

test("a player video longer than a minute can be shared to its end", () => {
  // The video starts late or plays slower: the viewer stopped at 85 s of a 120.4 s player and there is no next segment.
  const w = clipShareWindow({ center: 85, length: 10, segmentLength: 120.438, hasNext: false });
  assert.deepEqual([w.start, w.end], [80, 90]);
  assert.deepEqual(clipShareWindow({ center: 120, length: 20, segmentLength: 120.438, hasNext: false }).start, 100);
});

test("a very short segment keeps its own length as the boundary", () => {
  const w = clipShareWindow({ center: 0.5, length: 10, segmentLength: 1, hasNext: true });
  assert.deepEqual([w.start, w.end, w.segmentLength, w.maxEnd], [0, 10, 1, 61]);
});

test("the sheet offers the next segment only once the player's length is known", () => {
  assert.equal(sheetRunsOn({ nextSegment: "r--4", duration: 61.115 }), true);
  assert.equal(sheetRunsOn({ nextSegment: "r--4", duration: Number.NaN }), false);
  assert.equal(sheetRunsOn({ nextSegment: "r--4", duration: 0 }), false);
  assert.equal(sheetRunsOn({ nextSegment: "", duration: 60 }), false);
  // past what a share supports: drawn cut at 180 s, but that is not where the player's segment ends
  assert.equal(sheetRunsOn({ nextSegment: "r--4", duration: 213.004 }), false);
  const long = clipShareWindow({ center: 178, length: 10, segmentLength: 213.004, hasNext: false });
  assert.deepEqual([long.end, long.segmentLength, long.lengthKnown], [180, 180, false]);
  // not known: the window stays inside this segment's drawn minute
  const w = clipShareWindow({ center: 55, length: 20, segmentLength: Number.NaN, hasNext: false });
  assert.deepEqual([w.start, w.end, w.maxEnd], [40, 60, 60]);
});
