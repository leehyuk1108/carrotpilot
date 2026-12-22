import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import { signalTestTitle, signalTestView } from "../src/features/settings/signal_test.js";

const obd = { supported: true, enabled: true, started: true, registered: { address: "02:00:00:00:00:09" }, state: "standby" };
const board = { supported: true, registered: true, state: "connected", started: true };
const both = { obd, board, obdLoaded: true, boardLoaded: true };
const brief = (state) => { const v = signalTestView(state); return [v.outside, v.inside, v.line.key, v.enabled]; };

test("the buttons wait for both devices and the ignition, and say which one is missing", () => {
  assert.deepEqual(brief({}), ["loading", "loading", "needWait", false]);
  assert.deepEqual(brief(both), ["ready", "ready", "hint", true]);
  assert.deepEqual(brief({ ...both, obd: { ...obd, state: "disconnected" } }), ["ready", "ready", "hint", true]);   // it connects on demand
  const noObd = { ...obd, registered: null }, noBoard = { ...board, registered: false, state: "unregistered" };
  assert.deepEqual(brief({ ...both, obd: noObd, board: noBoard }), ["unregistered", "unregistered", "needBoth", false]);
  assert.deepEqual(brief({ ...both, obd: noObd }), ["unregistered", "ready", "needObd", false]);
  assert.deepEqual(brief({ ...both, board: noBoard }), ["ready", "unregistered", "needBoard", false]);
  assert.deepEqual(brief({ ...both, board: { ...board, state: "resting" } }), ["ready", "unavailable", "needBoard", false]);
  assert.deepEqual(brief({ ...both, obd: { ...obd, enabled: false } }), ["off", "ready", "needControl", false]);
  assert.deepEqual(brief({ ...both, obd: { ...obd, started: false }, board: { ...board, started: false } }), ["waiting", "ready", "needIgnition", false]);
  // the two panels poll apart: while only one has seen the ignition change, the buttons stay locked
  assert.deepEqual(brief({ ...both, obd: { ...obd, started: false } }), ["waiting", "ready", "needIgnition", false]);
  assert.deepEqual(brief({ ...both, board: { ...board, started: false } }), ["ready", "ready", "needIgnition", false]);
  assert.deepEqual(brief({ ...both, obd: { ...obd, started: false, enabled: false } }), ["off", "ready", "needControl", false]);
  assert.deepEqual(brief({ ...both, remote: true }), ["", "", "local", false]);
  assert.deepEqual(brief({ ...both, board: { ...board, supported: false } }), ["", "", "car", false]);
});

test("linked only when both lit; otherwise each device shows its own outcome", () => {
  assert.deepEqual(brief({ ...both, running: true }), ["running", "running", "testing", false]);
  assert.deepEqual(brief({ ...both, result: "linked" }), ["ok", "ok", "linked", true]);
  assert.equal(signalTestView({ ...both, result: "linked" }).linked, true);
  for (const result of ["cluster_failed", "cluster_offline", "cluster_old"]) {
    assert.deepEqual(brief({ ...both, result }), ["ok", "failed", result, true]);
  }
  for (const result of ["no_dongle", "lamps_failed"]) assert.deepEqual(brief({ ...both, result }), ["failed", "skipped", result, true]);
  for (const result of ["not_parked", "driver", "lamps_busy", "ignition", "error"]) {   // nothing was lit: no verdict on a device
    assert.deepEqual(brief({ ...both, result }), ["ready", "ready", result, true]);
    assert.equal(signalTestView({ ...both, result }).linked, false);
  }
});

test("every state, line and server error has its words in all three languages", () => {
  const source = readFileSync(new URL("../src/features/settings/signal_test.js", import.meta.url), "utf8");
  const text = new Function(source.slice(source.indexOf("const text ="), source.indexOf("export const signalTestTitle")) + "return text;")();
  const server = readFileSync(new URL("../../server/features/lowcan.py", import.meta.url), "utf8");
  const errors = ["ignition", "obd_off", "obd_unregistered", "no_dongle", "not_parked", "driver", "lamps_busy", "lamps_failed",
    "cluster_offline", "cluster_old", "cluster_failed"];
  for (const error of errors.filter((e) => !e.startsWith("cluster_"))) assert.ok(server.includes(`"${error}"`), error);
  const keys = Object.keys(text.ko);
  for (const key of [...errors, "ready", "waiting", "loading", "unregistered", "off", "searching", "unavailable", "old", "running", "ok", "failed", "skipped",
    "hint", "needBoth", "needObd", "needBoard", "needControl", "needIgnition", "needWait", "local", "car", "testing", "linked"]) assert.ok(keys.includes(key), key);
  for (const language of ["en", "zh"]) assert.deepEqual(Object.keys(text[language]), keys);
  assert.equal(signalTestTitle("ko"), "깜빡이 연동 시험");
});
