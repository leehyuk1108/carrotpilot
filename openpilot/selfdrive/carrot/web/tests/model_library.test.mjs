import assert from "node:assert/strict";
import test from "node:test";

import { externalModels, renderModelTabs } from "../src/features/tools/model_library.js";

const IDS = ["drivingModelTabs", "drivingModelsTitle", "internalModelPanel", "jetsonModelPanel", "egpuModelPanel",
  "tabInternalModel", "tabJetsonModel", "tabEgpuModel"];

function setup(t) {
  const saved = { document: globalThis.document, internal: globalThis.CarrotInternalModel, sync: globalThis.syncJetsonPanel };
  const elements = new Map(IDS.map((id) => [id, { dataset: {}, attributes: {},
    setAttribute(name, value) { this.attributes[name] = value; }, removeAttribute(name) { delete this.attributes[name]; } }]));
  const seen = { driving: null, jetson: null };
  globalThis.document = { getElementById: (id) => elements.get(id) };
  globalThis.CarrotInternalModel = { setDriving(name) { seen.driving = name; } };
  globalThis.syncJetsonPanel = (open) => { seen.jetson = open; };
  t.after(() => Object.assign(globalThis, { document: saved.document, CarrotInternalModel: saved.internal, syncJetsonPanel: saved.sync }));
  const el = (id) => elements.get(id);
  const open = () => ["internal", "jetson", "egpu"].filter((id) => el(`${id}ModelPanel`).hidden === false).join();
  const tabs = () => ["tabInternalModel", "tabJetsonModel", "tabEgpuModel"].filter((id) => !el(id).hidden).map((id) => el(id).textContent).join();
  return { el, open, tabs, seen };
}

const jetson = { jetson_connected: true, jetlink: { label: "jetSON", fresh: true, state: "ready", severity: "ok" } };
const egpu = { available: true, egpu_connected: true };

test("without anything attached there are no tabs, and a remembered host gets none", (t) => {
  const { el, open } = setup(t);
  for (const status of [{}, { jetlink: { label: "jetSON", state: "waiting", severity: "unknown", fresh: false } },
    { jetlink: { label: "iOS", state: "waiting", severity: "unknown", fresh: false } }]) {
    renderModelTabs(status);
    assert.equal(el("drivingModelTabs").hidden, true);
    assert.equal(open(), "internal");
  }
});

test("hot-plugging opens the attached place, and a poll never takes the user's tab", (t) => {
  const { el, open, tabs, seen } = setup(t);
  renderModelTabs(jetson);
  assert.equal(tabs(), "Internal,Jetson");
  assert.equal(open(), "jetson");
  assert.equal(seen.jetson, true);
  el("tabInternalModel").onclick();
  renderModelTabs(jetson);
  assert.equal(open(), "internal");
  assert.equal(seen.jetson, false);
  el("tabJetsonModel").onclick();
  renderModelTabs(egpu);   // The Jetson went, and with it the choice
  assert.equal(tabs(), "Internal,eGPU");
  assert.equal(open(), "egpu");
  renderModelTabs({ ...egpu, ...jetson });
  assert.equal(tabs(), "Internal,Jetson,eGPU");
  el("tabEgpuModel").onclick();
  renderModelTabs({ ...egpu, ...jetson });
  assert.equal(open(), "egpu");
  renderModelTabs({});
  assert.equal(open(), "internal");
});

test("a connection that drops or an update leaves the open card where it is", (t) => {
  const { open, tabs } = setup(t);
  renderModelTabs(jetson);
  renderModelTabs({ jetson_connected: false, jetlink: { label: "jetSON", fresh: false, severity: "error", state: "disconnected" } });
  assert.equal(tabs(), "Internal,Jetson");
  assert.equal(open(), "jetson");
  renderModelTabs({ jetson_connected: false, jetlink: { label: "jetSON", fresh: false, severity: "unknown", state: "updating" } });
  assert.equal(open(), "jetson");
});

test("a phone, a Mac and an eGPU that is not plugged in share the third tab under their own names", (t) => {
  const { open, tabs } = setup(t);
  for (const [label, name] of [["iOS", "Phone"], ["Android", "Phone"], ["MAC", "Mac"], ["Jetlink", "External"]]) {
    renderModelTabs({ jetlink: { label, fresh: true, severity: "ok", state: "ready" } });
    assert.equal(tabs(), `Internal,${name}`);
    assert.equal(open(), "egpu");
    renderModelTabs({});
  }
  renderModelTabs({ available: true, egpu_connected: false });
  assert.equal(tabs(), "Internal,eGPU");
  assert.equal(open(), "internal");
});

test("the tab of the model that drives is marked, and the built-in card is told", (t) => {
  const { el, seen } = setup(t);
  renderModelTabs({ ...jetson, jetlink: { ...jetson.jetlink, active: true } });
  assert.equal(el("tabJetsonModel").dataset.driving, "true");
  assert.equal(el("tabJetsonModel").attributes["aria-label"], "Jetson, driving now");
  assert.equal(seen.driving, "Jetson");
  renderModelTabs({ ...egpu, active: true });
  assert.equal(seen.driving, "eGPU");
  assert.equal(el("tabJetsonModel").attributes["aria-label"], undefined);
  renderModelTabs({});
  assert.equal(seen.driving, "");
});

test("a sleeping Jetson keeps its card, also while it wakes up", (t) => {
  const { el, open, tabs } = setup(t);
  const host = { label: "jetSON", fresh: false, active: false, severity: "unknown" };
  renderModelTabs({ jetlink: { ...host, state: "waiting", asleep: true } });
  assert.deepEqual([tabs(), open()], ["Internal,Jetson", "jetson"]);
  renderModelTabs({ jetlink: { ...host, state: "connecting" } });
  assert.deepEqual([tabs(), open()], ["Internal,Jetson", "jetson"]);
  renderModelTabs({ jetlink: { ...host, state: "waiting", asleep: false } });
  assert.equal(el("tabJetsonModel").hidden, true);
});

test("a Jetson never shows up as an eGPU", () => {
  const { jetson: jet, egpu: gpu } = externalModels({ available: true, jetlink: { label: "jetSON", fresh: true, active: true } });
  assert.deepEqual([jet.shown, jet.driving, gpu.shown, gpu.driving], [true, true, false, false]);
});
