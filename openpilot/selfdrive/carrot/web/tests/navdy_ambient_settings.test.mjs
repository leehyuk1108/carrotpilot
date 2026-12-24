import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";

const catalog = JSON.parse(await readFile(new URL("../../../carrot_settings.json", import.meta.url), "utf8"));
const keys = await readFile(new URL("../../../../common/params_keys.h", import.meta.url), "utf8");

test("Navdy ambient dark-off is an off-by-default on/off select next to the ambient module", () => {
  const setting = catalog.params.find((item) => item.name === "NavdyAmbientDarkOff");
  assert.ok(setting);
  assert.equal(setting.default, 0);
  assert.equal(setting.min, 0);
  assert.equal(setting.max, 1);
  assert.equal(setting.control, "select");
  for (const lang of ["ko", "en", "zh"]) assert.equal(setting.options[lang].length, 2);
  for (const field of ["title", "descr", "etitle", "edescr", "ctitle", "cdescr"]) assert.ok(setting[field]);
  const findGroup = (groups, id) => groups.find((group) => group.id === id)
    || groups.map((group) => findGroup(group.groups || [], id)).find(Boolean);
  assert.deepEqual(findGroup(catalog.menu, "NAVI_AMBIENT").params, ["NavdyAmbientModule", setting.name]);
  assert.match(keys, /\{"NavdyAmbientDarkOff", \{PERSISTENT, BOOL, "0"\}\}/);
});

test("the Bluetooth input's ambient module is an off-by-default None/Installed select on the navigation page", () => {
  const setting = catalog.params.find((item) => item.name === "NavdyAmbientModule");
  assert.ok(setting);
  assert.equal(setting.default, 0);
  assert.equal(setting.min, 0);
  assert.equal(setting.max, 1);
  assert.equal(setting.control, "select");
  assert.deepEqual(setting.options.ko, ["없음", "있음"]);
  for (const lang of ["ko", "en", "zh"]) assert.equal(setting.options[lang].length, 2);
  for (const field of ["title", "descr", "etitle", "edescr", "ctitle", "cdescr"]) assert.ok(setting[field]);
  const findGroup = (groups, id) => groups.find((group) => group.id === id)
    || groups.map((group) => findGroup(group.groups || [], id)).find(Boolean);
  assert.deepEqual(findGroup(catalog.menu, "SYS_NAVI").groups.map((group) => group.params),
    [["CarrotNaviSource", "NavdyConnectionMode"], [setting.name, "NavdyAmbientDarkOff"], ["MapboxStyle"]]);
  assert.equal(setting.title, "앰비언트 모듈");
  assert.match(keys, /\{"NavdyAmbientModule", \{PERSISTENT, BOOL, "0"\}\}/);
});
