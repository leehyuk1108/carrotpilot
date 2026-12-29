"use strict";

// The driving model card on Tools has one tab for each place a model can run: the comma itself, a Jetson,
// and an eGPU (or a phone or a Mac). This file decides which tabs there are; every tab draws its own card.

const EN = {
  heading: "Driving model",
  tab_internal: "Internal", tab_jetson: "Jetson", tab_egpu: "eGPU", tab_phone: "Phone", tab_mac: "Mac", tab_host: "External",
  tab_driving: "{name}, driving now",
};
const HOST_TABS = { iOS: "tab_phone", Android: "tab_phone", MAC: "tab_mac" };
const LINKING = ["connecting", "loading", "ready", "updating"];

function t(key, values = {}) {
  const text = typeof getUIText === "function" ? getUIText(`model_library_${key}`, EN[key]) : EN[key];
  return text.replace(/\{(\w+)\}/g, (_match, name) => values[name] ?? "");
}

/* Whether the eGPU has the card. One that was only here before leaves it to a host that gives no answer: nothing else would say why. */
export function ownEgpu(status) {
  return status?.egpu_connected === true || (status?.available === true && !status?.jetlink?.unanswered);
}

/* What is attached. `shown`: has a tab. `live`: worth opening by itself. `driving`: its model drives now. */
export function externalModels(status) {
  const host = status?.jetlink || null;
  const isJetson = host?.label === "jetSON";
  // "waiting" without a fault only means that a host was here before.
  const live = Boolean(host) && (host.fresh === true || host.active === true || host.asleep === true);
  const linked = Boolean(host) && (live || host.severity === "error" || LINKING.includes(host.state));
  const jetson = {
    shown: status?.jetson_connected === true || (isJetson && linked),
    live: status?.jetson_connected === true || (isJetson && live),
    driving: isJetson && host.active === true,
    name: t("tab_jetson"),
  };
  const phone = linked && !isJetson;
  const own = ownEgpu(status);
  const egpu = {
    shown: status?.egpu_connected === true || (!jetson.shown && (own || phone)),
    live: status?.egpu_connected === true || (phone && live),
    driving: status?.active === true || (!isJetson && host?.active === true),
    name: t(own || !host ? "tab_egpu" : HOST_TABS[host.label] || "tab_host"),
  };
  return { jetson, egpu };
}

// Tabs select a card only. A status update must never apply a model or steal the user's tab.
export function renderModelTabs(status) {
  const group = document.getElementById("drivingModelTabs");
  if (!group) return;
  const external = externalModels(status);
  const { jetson, egpu } = external;
  const tabs = [
    ["internal", document.getElementById("tabInternalModel"), { shown: true, name: t("tab_internal") }],
    ["jetson", document.getElementById("tabJetsonModel"), jetson],
    ["egpu", document.getElementById("tabEgpuModel"), egpu],
  ];
  document.getElementById("drivingModelsTitle").textContent = t("heading");
  group.hidden = !jetson.shown && !egpu.shown;
  for (const [, button, place] of tabs) {
    button.hidden = !place.shown;
    button.textContent = place.name;
    button.dataset.driving = String(Boolean(place.driving));
    if (place.driving) button.setAttribute("aria-label", t("tab_driving", { name: place.name }));
    else button.removeAttribute("aria-label");
  }

  function show(id) {
    group.dataset.open = id;
    for (const [key, button] of tabs) {
      const active = key === id;
      button.ariaPressed = String(active);
      document.getElementById(key + "ModelPanel").hidden = !active;
    }
    globalThis.syncJetsonPanel?.(id === "jetson", status);
  }
  for (const [key, button] of tabs) {
    button.onclick = () => {
      if (button.hidden) return;
      group.dataset.choice = key;
      show(key);
    };
  }
  const shown = { internal: true, jetson: jetson.shown, egpu: egpu.shown };
  if (!shown[group.dataset.choice]) delete group.dataset.choice;
  const opens = jetson.live ? "jetson" : egpu.live ? "egpu" : "";
  // A connection that drops for a moment leaves the card where it is.
  const stays = shown[group.dataset.open] ? group.dataset.open : "internal";
  show(group.dataset.choice || opens || stays);
  globalThis.CarrotInternalModel?.setDriving?.(jetson.driving ? jetson.name : egpu.driving ? egpu.name : "");
}
