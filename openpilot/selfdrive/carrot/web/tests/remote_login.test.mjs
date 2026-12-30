import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

// The login page of the remote access is one string in server/remote_gate.py: its script, on a page made of stand-ins.
const source = readFileSync(new URL("../../server/remote_gate.py", import.meta.url), "utf8");
const script = source.match(/LOGIN_PAGE = """[\s\S]*?<script>([\s\S]*?)<\/script>/)[1];

function page(password, answer = null) {
  const heard = {}, sent = [], moved = [];
  const element = (id) => ({ id, value: "", textContent: "", readOnly: false, selected: 0, focus() {}, select() { this.selected += 1; },
    addEventListener: (name, call) => { heard[`${id}.${name}`] = call; } });
  const elements = Object.fromEntries(["f", "pw", "msg", "show"].map((id) => [id, element(id)]));
  vm.runInNewContext(script, {
    document: { getElementById: (id) => elements[id] }, location: { replace: (to) => moved.push(to) },
    fetch: async (url, { body }) => {
      sent.push(JSON.parse(body).password);
      const other = await answer?.(sent.length);
      if (other) return { ok: false, status: other[0], json: async () => other[1] };
      const ok = sent.at(-1) === password;
      return { ok, status: ok ? 200 : 401, json: async () => (ok ? { ok } : { error: "wrong_password" }) };
    },
  });
  const { pw, msg } = elements;
  const put = (text, event) => { if (!pw.readOnly) { pw.value = text; heard["pw.input"](event); } };
  return { pw, msg, sent, moved, put,
    tap: () => heard["pw.click"](),
    type: (text, inputType = "insertText") => put(pw.value + text, { inputType }),
    fill: (text) => put(text, {}),
    login: () => heard["f.submit"]({ preventDefault() {} }) };
}

test("the right password typed after a wrong one is not added to it", async () => {
  const { pw, msg, sent, moved, tap, type, login } = page("the right one");
  tap(); type("wrong guess");
  await login();
  assert.equal(pw.value, "", "nothing may stay behind the dots");
  assert.match(msg.textContent, /11자/);
  tap(); type("the right one");
  await login();
  assert.deepEqual([sent, moved], [["wrong guess", "the right one"], ["/"]]);
});

test("a tap clears what the browser filled in, but not what was typed", async () => {
  const { sent, tap, type, fill, login } = page("the right one");
  fill("saved long ago");
  tap(); type("the right");
  tap(); type(" one", "insertReplacementText");
  tap();
  await login();
  assert.deepEqual(sent, ["the right one"]);
});

test("what the browser filled in is sent when nobody touches it", async () => {
  const { fill, moved, login } = page("the right one");
  fill("the right one");
  await login();
  assert.deepEqual(moved, ["/"]);
});

test("what the browser fills in over a typed one is cleared by a tap too", async () => {
  const { sent, tap, type, fill, login } = page("the right one");
  tap(); type("the r");
  fill("saved long ago");
  tap(); type("the right one");
  await login();
  assert.deepEqual(sent, ["the right one"]);
});

test("nothing stays in the field while the device is locked out", async () => {
  const { pw, msg, sent, moved, tap, type, login } = page("the right one", (count) => (count === 1 ? [429, { error: "locked", retry_after: 200 }] : null));
  tap(); type("the right one");
  await login();
  assert.equal(pw.value, "");
  assert.match(msg.textContent, /200초/);
  tap(); type("the right one");
  await login();
  assert.deepEqual([sent, moved], [["the right one", "the right one"], ["/"]]);
});

test("after another refusal it can be sent again as it is, or typed anew", async () => {
  for (const anew of [false, true]) {
    const { pw, sent, moved, tap, type, login } = page("the right one", (count) => (count === 1 ? [409, { error: "auth_changed" }] : null));
    tap(); type("the right one");
    await login();
    assert.deepEqual([pw.value, pw.selected], ["the right one", 1]);
    if (anew) { tap(); type("the right one"); }
    await login();
    assert.deepEqual([sent, moved], [["the right one", "the right one"], ["/"]]);
  }
});

test("the field takes nothing while the answer is awaited, and works again when it does not come", async () => {
  let end;
  const { pw, msg, sent, type, login } = page("the right one", (count) => (count === 1 ? new Promise((_, no) => { end = no; }) : null));
  type("😀 seven");
  const first = login();
  await login();
  type("more");
  assert.deepEqual([pw.value, sent.length], ["😀 seven", 1]);
  end(new Error("gone"));
  await first;
  assert.equal(pw.readOnly, false);
  assert.match(msg.textContent, /연결하지 못했습니다/);
  await login();
  assert.match(msg.textContent, /방금 7자/, "as the comma counts them");
});
