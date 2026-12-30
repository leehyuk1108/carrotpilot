import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import { egoModel, egoState, lampLevels } from "../src/features/drive/contents/traverse_live/pretty_ego.js";
import { LiveState, laneTypes } from "../src/features/drive/contents/traverse_live/state.js";
import "../js/realtime/raw_capnp.js";

function sample(flags, turn = 0, car = {}, bus = 0) {
  const st = new LiveState();
  st.egoModel = egoModel("CHEVROLET_BOLT_EUV");
  st.onCarState({ canValid: true, ...car }, 10);
  st.onCanFrames([{ bus, addr: 0x140, age: 0, d: Uint8Array.of(flags, 0, turn, 0) }], 10);
  return st;
}

test("EV, EUV and pedal configurations share one car, Volt and unknown cars keep the fallback", () => {
  for (const name of ["BOLT", "BOLT_EV", "BOLT_EUV", "BOLT_CC", "BOLT_ACC_PEDAL"]) {
    assert.equal(egoModel("CHEVROLET_" + name), "bolt");
  }
  assert.equal(egoModel("CHEVROLET_TRAVERSE"), "traverse");
  assert.equal(egoModel("CHEVROLET_VOLT"), "generic");
  assert.equal(egoModel("HYUNDAI_ELANTRA"), "elantra");
  for (const name of ["HYUNDAI_ELANTRA_2021", "HYUNDAI_ELANTRA_GT_I30"]) assert.equal(egoModel(name), "generic", "they look different");
  assert.equal(egoModel(undefined), "generic");
  assert.equal(egoState(new LiveState(), 10), null);
});

test("cluster and web use identical silhouettes and lamp masks", () => {
  for (const file of ["ego_bolt", "ego_bolt_lamp", "ego_traverse", "ego_traverse_lamp"]) {
    const read = (path) => readFileSync(new URL(path + "/" + file + ".png", import.meta.url));
    assert.deepEqual(read("../assets/pretty"), read("../../cluster/assets/layout2_vehicles"));
  }
});

test("Bolt tail strips are separate from the two brake lamps, high stop lamp and reverse light", () => {
  for (const [flags, level] of [[0, 0], [2, 1], [0x12, 2], [0x92, 3]]) {
    const state = egoState(sample(flags, 0, { brakePressed: true }), 10);
    assert.equal(state.lamps, level);
    assert.deepEqual(lampLevels(state), { left: 0, right: 0, stop: 0, tail: level ? 0.72 : 0, reverse: 0 });
  }
  const reversing = egoState(sample(0x40, 0, { gearShifter: "reverse" }), 10);
  assert.deepEqual(lampLevels(reversing), { left: 1, right: 1, stop: 1, tail: 0, reverse: 1 });
});

test("turn and hazards flash the bumper without flashing the centre stop lamp", () => {
  const state = egoState(sample(0x52, 0, { leftBlinker: true }), 10);
  const dark = { left: { lit: 0 }, right: { lit: 0 } };
  assert.deepEqual(lampLevels(state, dark), { left: 0, right: 1, stop: 1, tail: 0.72, reverse: 0 });
  const hazard = egoState(sample(0x52, 0x80), 10);
  assert.deepEqual(lampLevels(hazard, dark), { left: 0, right: 0, stop: 1, tail: 0.72, reverse: 0 });
  assert.equal(lampLevels(hazard, { left: { lit: 1 }, right: { lit: 1 } }).right, 1);
});

test("stale data, bus echoes and invalid CAN cannot keep lamps on", () => {
  const st = sample(0x52, 0x80, { gearShifter: "reverse" });
  for (const s of [egoState(st, 12), egoState(sample(0x52, 0, { canValid: false }), 10),
    egoState(sample(0x52, 0, { canTimeout: true }), 10), egoState(sample(0x52, 0, {}, 130), 10)]) {
    assert.deepEqual(lampLevels(s), { left: 0, right: 0, stop: 0, tail: 0, reverse: 0 });
  }
  st.onCarState({ canValid: true, brakeLightsValid: true, brakeLights: true }, 14);
  assert.deepEqual(lampLevels(egoState(st, 14)), { left: 1, right: 1, stop: 1, tail: 0, reverse: 0 });
});

// cereal.Event(carState) from pycapnp with an Elantra AD's lamps and lines: brakeLights, tail lamps and low beam on, the
// stock camera's lines for the screens only (stockLaneMarkings.displayOnly, not supported): left solid, right dashed
const ELANTRA_BASE64 = "AAAAADsAAAAAAAAAAgABAAAAAAAAAAAAFQAAAAAAAAAAAAAAHAAVAAAAoEEAAAAAEAQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAACgAAAAFAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAACAAAAAEAAAAAAAAAAAAAAAAAAAAAAAAABwAAAAAAAAAIAP7///8AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA";

test("an Elantra's lamps and lines come from what card reads of them", () => {
  const car = globalThis.CarrotRawCapnp.decodeHudEvent("carState", Uint8Array.from(Buffer.from(ELANTRA_BASE64, "base64")));
  assert.deepEqual(car.exteriorLamps, { valid: true, parkingLights: true, lowBeam: true, highBeam: false });
  assert.deepEqual([car.stockLaneMarkings.supported, car.stockLaneMarkings.displayOnly], [false, true]);
  const st = new LiveState();
  st.egoModel = egoModel("HYUNDAI_ELANTRA");
  st.onCarState(car, 10);
  assert.deepEqual(laneTypes(st, 10), [0, 1, 2, 0]);
  const state = egoState(st, 10);
  assert.deepEqual([state.model, state.lamps, state.brake, state.hazard], ["elantra", 2, true, false]);
  assert.deepEqual(lampLevels(state), { left: 1, right: 1, stop: 1, tail: 0.38, reverse: 0 }, "where it has no model of its own it is any other car");
  for (const [lamps, level] of [[{}, 0], [{ parkingLights: true }, 1], [{ parkingLights: true, lowBeam: true, highBeam: true }, 3]]) {
    st.onCarState({ canValid: true, brakeLightsValid: true, exteriorLamps: { valid: true, ...lamps } }, 11);
    assert.deepEqual([egoState(st, 11).lamps, egoState(st, 11).brake], [level, false]);
  }
  const dark = { model: "elantra", brake: false, lamps: 0, reverse: false, hazard: false, left: false, right: false };
  assert.deepEqual(egoState(st, 13), dark, "it stays the car that it is when it falls silent, without its lamps");
  st.onCarState({ canValid: true, exteriorLamps: { valid: false } }, 14);
  assert.deepEqual(egoState(st, 14), dark, "and while card does not know its lamps");
  st.egoModel = "generic";
  assert.equal(egoState(st, 14), null, "nothing is known of any other car then");
  st.onCarState({ canValid: true, exteriorLamps: { valid: true, lowBeam: true } }, 15);
  assert.deepEqual([egoState(st, 15).model, egoState(st, 15).lamps, egoState(st, 17)], ["generic", 2, null]);
  assert.equal(st.cs.slm, null);
});

test("an Elantra turns with amber lamps of their own and goes on braking beside them", () => {
  const st = new LiveState();
  st.egoModel = "elantra";
  st.onCarState({ canValid: true, brakeLightsValid: true, brakeLights: true, leftBlinker: true, gearShifter: "reverse", exteriorLamps: { valid: true, parkingLights: true } }, 10);
  const state = egoState(st, 10), signals = { left: { lit: 0.8 }, right: { lit: 0 } };
  assert.deepEqual(lampLevels(state, signals, 0.8), { left: 1, right: 1, stop: 1, tail: 0.8, reverse: 1, turnLeft: 0.8, turnRight: 0 });
  assert.deepEqual(lampLevels({ ...state, brake: false, lamps: 0, hazard: true, reverse: false }, { left: { lit: 1 }, right: { lit: 1 } }, 0.8),
    { left: 0, right: 0, stop: 0, tail: 0, reverse: 0, turnLeft: 1, turnRight: 1 });
});
