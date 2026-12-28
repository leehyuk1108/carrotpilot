import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";

import { loadWindowView, saveWindowArea, takeWindowPhoto } from "../src/features/settings/extensions/window_view/api.js";
import { registerWindowViewSettingsExtension } from "../src/features/settings/extensions/window_view/index.js";
import { movedCorner, stageOffset, startingArea } from "../src/features/settings/extensions/window_view/panel.js";
import { drawSight, glassOf, lookOf, outlineOf, pixelAt, sightOf } from "../src/features/settings/extensions/window_view/sight.js";

const cases = JSON.parse(await readFile(new URL("./fixtures/window_sight.json", import.meta.url)));
const near = (value, expected, by, what) => assert.ok(Math.abs(value - expected) < by, `${what}: ${value} is not ${expected}`);

test("the preview shows what the panel shows (tests/test_cluster_window.py writes the numbers)", () => {
  assert.equal(cases.length, 4);
  for (const { size, lens, corners, sight, at } of cases) {
    const seen = sightOf(corners, size, lens);
    ["turn", "lean", "left", "top", "wide", "high"].forEach((name, index) => near(seen[name], sight[index], 1e-9, name));
    near(seen.aspect, seen.wide / seen.high, 1e-9, "aspect");
    for (const [across, down, x, y] of at) {
      const pixel = pixelAt(seen, across, down, size, lens);
      near(pixel[0], x, 1e-6, "x");
      near(pixel[1], y, 1e-6, "y");
    }
  }
});

test("the outline goes once around what is shown", () => {
  const { size, lens, corners, at } = cases[0];
  const line = outlineOf(sightOf(corners, size, lens), size, lens, 4);
  assert.equal(line.length, 16);
  near(line[0][0] * size[0], at[0][2], 1e-6, "first corner");
  near(line[8][1] * size[1], at[3][3], 1e-6, "opposite corner");
});

test("the glass and its colours are the panel's", () => {
  for (const { size, lens, corners, glass, looks } of cases) {
    const sides = glassOf(corners, size, lens, sightOf(corners, size, lens), 400, 300);
    glass.flat().forEach((value, index) => near(sides.flat()[index], value, 1e-6, "glass"));
    for (const [rgb, gain, inside, shown] of looks) lookOf(rgb, gain, inside).forEach((value, n) => near(value, shown[n], 1e-6, `${rgb}`));
  }
  const { size, lens } = cases[0];
  for (const flat of [[[0.75, 0.3], [0.75, 0.3], [0.95, 0.6], [0.95, 0.6]], [[0.1, 0.2], [0.3, 0.6], [0.3, 0.6], [0.1, 0.2]]]) {
    assert.deepEqual(glassOf(flat, size, lens, sightOf(flat, size, lens), 400, 300), Array(4).fill([0, 0, 1e4]));
  }
  for (const more of [0.0017, 0.004, 0.02]) {
    const thin = [[0.75, 0.3], [0.75 + more, 0.3], [0.95 + more, 0.6], [0.95, 0.6]], sight = sightOf(thin, size, lens);
    const kinds = [150, 416, 660, 1100].map((wide) => glassOf(thin, size, lens, sight, wide, wide * 0.75).map((side) => side[2] === 1e4).join());
    assert.equal(new Set(kinds).size, 1, kinds.join(" / "));
  }
});

test("the preview takes each point from its place and leaves out the lamp's purple", () => {
  const { size, lens, corners } = cases[0];
  const [width, height] = [size[0] / 4, size[1] / 4];
  const photo = { width, height, data: new Uint8ClampedArray(width * height * 4) };
  for (let y = 0; y < height; y += 1) {
    for (let x = 0; x < width; x += 1) photo.data.set([...Array(3).fill((x / width) * 255), 255], (y * width + x) * 4);
  }
  const sight = sightOf(corners, size, lens);
  const drawn = (picture) => drawSight(picture, { width: 40, height: 30, data: new Uint8ClampedArray(40 * 30 * 4) }, corners, sight, size, lens);
  const out = drawn(photo);
  const at = (15 * 40 + 20) * 4;
  const light = pixelAt(sight, 20.5 / 40, 15.5 / 30, size, lens)[0] / size[0];
  const gains = [...Array(200).keys()].map((n) => 1 + n / 100);          // of the brightest parts: whichever it is, this point fits it
  assert.ok(gains.some((gain) => Math.abs(lookOf([light, light, light], gain)[1] * 255 - out.data[at + 1]) < 1.5));
  assert.equal(out.data[at + 3], 255);
  const dim = { width, height, data: photo.data.map((value, index) => (index % 4 === 3 ? 255 : 30)) };           // brightened for the photo: dark
  const lighter = { ...dim, data: dim.data.map((value, index) => (index % 4 === 3 ? 255 : value * 4)) };         // on the monitor all the same
  const shown = (picture, brighter) => drawSight(picture, { width: 40, height: 30, data: new Uint8ClampedArray(40 * 30 * 4) },
    corners, sight, size, lens, brighter).data.slice(at, at + 3);
  assert.deepEqual(shown(lighter, 4), shown(dim, 1));
  assert.ok(shown(lighter, 1)[1] > shown(lighter, 4)[1] + 60);
  const purple = { width: 8, height: 8, data: new Uint8ClampedArray(8 * 8 * 4).map((_, index) => [200, 80, 180, 255][index % 4]) };
  const [red, green, blue] = drawn(purple).data.slice(at, at + 3);
  assert.ok(Math.abs(red - green) < 12 && blue >= red, `${red} ${green} ${blue}`);
});

test("corners stay in the picture, and each window's half of it is on the stage", () => {
  assert.deepEqual(movedCorner([0.5, 0.5], 0.1, -0.7), [0.6, 0]);
  assert.deepEqual(movedCorner([0.98, 0.2], 0.1, 0.00004), [1, 0.2]);
  for (const { corners } of cases) {
    const side = corners[0][0] > 0.5 ? "left" : "right";
    for (const [x] of corners) assert.ok(x >= stageOffset(side) && x <= stageOffset(side) + 1 / 1.8, `${side} ${x}`);
  }
});

test("a saved side is taken, the other one is the usual", () => {
  const usual = { left: [[1, 1]], right: [[2, 2]] };
  const area = startingArea({ left: [[3, 3]] }, usual);
  assert.deepEqual(area, { left: [[3, 3]], right: [[2, 2]] });
  area.right[0][0] = 9;
  assert.equal(usual.right[0][0], 2);
});

test("the requests, and what went wrong in the page's own words", async () => {
  const asked = [];
  const answer = (body, headers = {}, ok = true) => ({
    ok, statusText: "Conflict", headers: new Map(Object.entries(headers)), json: async () => body, blob: async () => body,
  });
  const target = { answers: [], fetch: async (url, options) => { asked.push([url, options]); return target.answers.shift(); } };
  target.answers = [answer({ area: null }), answer({ area: 1 }), answer({ area: null }), answer("picture", { "X-Camera-Size": "1344x760", "X-Camera-Gain": "2.500" })];
  assert.deepEqual(await loadWindowView({}, target), { area: null });
  await saveWindowArea({ left: [[0, 0]], right: [[1, 1]], other: 1 }, target);
  await saveWindowArea(null, target);
  assert.deepEqual(await takeWindowPhoto({}, target), { blob: "picture", size: [1344, 760], gain: 2.5 });
  assert.deepEqual(asked.map(([url, { method }]) => [url, method || "GET"]), [["/api/window_view", "GET"], ["/api/window_view/area", "POST"],
    ["/api/window_view/area", "POST"], ["/api/window_view/photo", "POST"]]);
  assert.deepEqual(asked.slice(1, 3).map(([, { body }]) => JSON.parse(body)), [{ left: [[0, 0]], right: [[1, 1]] }, { reset: true }]);
  target.answers = [answer({ error_code: "window_view_busy", error: "x" }, {}, false), answer("picture", {})];
  await assert.rejects(takeWindowPhoto({}, target), { code: "window_view_busy" });
  await assert.rejects(takeWindowPhoto({}, target), /no camera size/);
});

test("the editor stands only on the setting's own page", () => {
  let extension = null;
  registerWindowViewSettingsExtension({ register: (value) => { extension = value; } });
  const root = { querySelector: (query) => (query === '[data-setting-name="ClusterHudBlinkerWindow"]' ? {} : null) };
  const at = (detailMode, detailName) => Boolean(extension.matches({ detailMode, detailName, root }));
  assert.equal(at(true, "ClusterHudBlinkerWindow"), true);
  assert.equal(at(false, "ClusterHudBlinkerWindow"), false);
  assert.equal(at(true, "ClusterHud"), false);
});

test("every line of the editor is there in all three languages", async () => {
  const panel = await readFile(new URL("../src/features/settings/extensions/window_view/panel.js", import.meta.url), "utf8");
  const keys = [...new Set(panel.match(/window_area_[a-z_]+/g))];
  assert.ok(keys.length > 15);
  for (const language of ["ko", "en", "zh"]) {
    const words = await readFile(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8");
    for (const key of keys) assert.ok(words.includes(`    ${key}: "`), `${language} ${key}`);
  }
});
