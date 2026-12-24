import assert from "node:assert/strict";
import { readFileSync, existsSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");

test("device support panels load before their binders without restoring retired bundles", () => {
  const html = read("index.html");
  for (const name of ["remote_support", "jetson"]) {
    assert.ok(html.indexOf(`/js/pages/${name}.js`) > 0);
    assert.ok(html.indexOf(`/js/pages/${name}.js`) < html.indexOf("/js/pages/setting_device_actions.js"));
  }
  assert.ok(html.includes('/css/pages/remote_support.css'));
  assert.ok(html.includes('/js/generated/logs.js'));
  assert.ok(html.includes('/css/generated/settings.css'));
  for (const name of ["css/pages/settings/base.css", "css/pages/settings/device.css", "css/pages/settings/panels.css", "js/pages/logs/dashcam.js"]) {
    assert.equal(existsSync(new URL(`../${name}`, import.meta.url)), false);
  }
});

function panelContext() {
  const elements = new Map();
  const element = (id) => {
    if (!elements.has(id)) elements.set(id, { textContent: "", disabled: false, hidden: false, dataset: {}, removeAttribute() {} });
    return elements.get(id);
  };
  const context = vm.createContext({
    URL, document: { hidden: false, addEventListener() {}, getElementById: element, querySelectorAll: () => [] },
    CURRENT_PAGE: "tools",
    clearTimeout() {}, setTimeout() {},
  });
  vm.runInContext(read("js/pages/remote_support.js"), context);
  return context;
}

test("the login link allowlist rejects injected origins and credentials", () => {
  const context = panelContext();
  for (const url of ["javascript:alert(1)", "http://login.tailscale.com/a/x", "https://login.tailscale.com.evil.test/a/x", "https://user@login.tailscale.com/a/x"]) {
    assert.equal(context.remoteLoginUrl(url), "");
  }
  assert.equal(context.remoteLoginUrl("https://login.tailscale.com/a/test-only"), "https://login.tailscale.com/a/test-only");
});
