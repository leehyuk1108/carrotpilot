import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";

const read = (path) => readFile(new URL(path, import.meta.url), "utf8");

test("the card shadow token can stand in a list with a ring", async () => {
  // "none" inside a shadow list voids the whole declaration: the open group and the search field lost their rings in dark.
  const tokens = await read("../src/foundation/tokens/semantic.css");
  for (const [, value] of tokens.matchAll(/--c-(?:card|bar)-shadow:\s*([^;]+);/g)) assert.notEqual(value.trim(), "none");
});

test("search results on a phone are not pushed below the group cards", async () => {
  const css = await read("../src/features/settings/styles/search.css");
  assert.match(css, /\.is-inline-search #groupList > :not\(\.setting-inline-search-slot\) \{\s*display: none !important;/);
});

test("the web page does not show the old name", async () => {
  for (const path of ["../js/translations/ko.js", "../navigation.html", "../js/pages/navigation_map.js", "../js/pages/remote_access.js"]) {
    const text = (await read(path)).split("\n").filter((line) => !/^\s*(?:\/\/|\*|\/\*)/.test(line)).join("\n");
    assert.doesNotMatch(text, /당근/, path);
  }
});

test("every web sound sample has a Korean name", async () => {
  const sounds = await read("../js/realtime/web_sound.js");
  const ko = await read("../js/translations/ko.js");
  const names = new Set([...sounds.matchAll(/file: "([a-z0-9_]+)\.wav"/g)].map((match) => match[1]));
  assert.ok(names.size > 20);
  for (const name of names) assert.match(ko, new RegExp(`web_sound_name_${name}: "`), name);
});
