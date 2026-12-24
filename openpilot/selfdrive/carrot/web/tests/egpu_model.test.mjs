import assert from "node:assert/strict";
import test from "node:test";

import { describeEgpu, modelDisplayName } from "../src/features/tools/egpu_model.js";

test("Light speed 2 has its own eGPU name", () => {
  assert.equal(modelDisplayName({ model_id: "comma-light-speed-2-b92fc482-b4dead3e" }), "Light speed 2");
});

test("Light speed has its own eGPU name", () => {
  assert.equal(modelDisplayName({ model_id: "comma-light-speed-c7cbe5de-33ba0928" }), "Light speed");
});

test("BMRLNAP v6 model gets a friendly eGPU name", () => {
  const status = { model_id: "comma-bmrlanpv6-9d683c06-f3669cb7" };
  assert.equal(modelDisplayName(status), "BMRLNAP v6");
});

test("TGC model gets a friendly eGPU name", () => {
  const status = { model_id: "comma-pr38739-tgc-a2e422ee-1791d594" };
  assert.equal(modelDisplayName(status), "TGC");
});

test("Time-to-Go model gets a friendly eGPU name", () => {
  const status = { model_id: "comma-pr38726-time-to-go-5a658611-39131097" };
  assert.equal(modelDisplayName(status), "Time to Go");
});

test("explicit model display name takes priority", () => {
  assert.equal(modelDisplayName({ display_name: "Experimental model", model_id: "comma-pr38726-time-to-go" }), "Experimental model");
});

test("unknown models keep the generic title of the card", () => {
  assert.equal(describeEgpu({ model_id: "unknown-model" }).name, "eGPU driving model");
});

test("Cinque v2 model gets a distinct friendly eGPU name", () => {
  const status = { model_id: "comma-pr38823-cinque-v2-37bfa141-09d080f3" };
  assert.equal(modelDisplayName(status), "Cinque v2");
  assert.equal(modelDisplayName({ model_id: "comma-pr38771-cinque-terre-68b5f8e4-e8d82173" }), "Cinque Terre");
});

test("Cinque v3 has its own eGPU name", () => {
  assert.equal(modelDisplayName({ model_id: "comma-pr38932-cinque-v3-892fc3a1-e758b96d" }), "Cinque v3");
  assert.equal(modelDisplayName({ model_id: "comma-pr39047-mdm-v1-bea3fd4f-4fe66440" }), "Mountain Dew");
  assert.equal(modelDisplayName({ model_id: "comma-pr39047-mdm-v1-4bfb5340-e20cde17" }), "Mountain Dew");
});

test("retrained Mountain Dew uses the version-free family name", () => {
  assert.equal(modelDisplayName({ model_id: "comma-pr39047-mdm-retrained-6f4c0faf-256f2178" }), "Mountain Dew");
});
