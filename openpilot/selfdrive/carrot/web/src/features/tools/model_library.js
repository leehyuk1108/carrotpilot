"use strict";
const EN = {
  heading: "Driving model", builtin: "Internal model", external: "External model",
  help: "Reboot comma while parked with the ignition off to apply your choice. The first download needs internet access.",
  current: "This boot", next: "Next boot", saved: "Saved. Reboot comma to apply.", select: "Select model",
  noo: "Navigation input", no_noo: "No navigation input", shared: "Only N16 in this eGPU list uses navigation route inputs.",
};
function t(key) { return typeof getUIText === "function" ? getUIText(`model_library_${key}`, EN[key]) : EN[key]; }
function text(tag, value) { const e = document.createElement(tag); e.textContent = value; return e; }
async function action(kind, model) {
  try {
    const response = await postJson("/api/egpu/model/library", { action: kind, model });
    renderLibrary(response.library, true);
    if (kind === "select" && typeof showAppToast === "function") showAppToast(t("saved"));
    globalThis.CarrotEgpuModel?.refresh();
    return true;
  } catch (error) {
    if (typeof showAppToast === "function") showAppToast(error?.message || String(error), { tone: "error" });
    return false;
  }
}

// Tabs select an editor only. A status update must never apply a model or steal the user's tab.
export function renderModelTabs(status) {
  const group = document.getElementById("drivingModelTabs");
  if (!group) return;
  const internal = document.getElementById("tabInternalModel");
  const jetson = document.getElementById("tabJetsonModel");
  const egpu = document.getElementById("tabEgpuModel");
  const hasJetson = status?.jetson_connected === true;
  const connectedEgpu = status?.egpu_connected === true;
  // The card also reports a phone or an eGPU that does not connect. Its tab stays, but does not open by itself.
  const card = document.getElementById("egpuModelCard");
  const hasEgpu = connectedEgpu || (!hasJetson && Boolean(card) && !card.hidden);
  const host = !connectedEgpu && !status?.available ? status?.jetlink : null;
  document.getElementById("drivingModelsTitle").textContent = t("heading");
  internal.textContent = t("builtin");
  jetson.textContent = t("external") + " · Jetson";
  egpu.textContent = t("external") + " · " + (host?.label || "eGPU");
  jetson.hidden = !hasJetson;
  egpu.hidden = !hasEgpu;
  group.hidden = !hasJetson && !hasEgpu;

  const tabs = [["internal", internal], ["jetson", jetson], ["egpu", egpu]];
  function show(id) {
    for (const [key, button] of tabs) {
      const active = key === id;
      button.ariaPressed = String(active);
      document.getElementById(key + "ModelPanel").hidden = !active;
    }
    globalThis.syncJetsonPanel?.(id === "jetson", Boolean(status?.jetson));
  }
  for (const [key, button] of tabs) {
    button.onclick = () => {
      if (button.hidden) return;
      group.dataset.choice = key;
      show(key);
    };
  }
  const choice = group.dataset.choice;
  if ((choice === "jetson" && !hasJetson) || (choice === "egpu" && !hasEgpu)) delete group.dataset.choice;
  show(group.dataset.choice || (hasJetson ? "jetson" : connectedEgpu || (hasEgpu && host?.fresh === true) ? "egpu" : "internal"));
}

export function renderLibrary(library, force = false) {
  const editor = document.getElementById("modelLibraryEditor");
  if (!editor || !library?.models) return;
  if (!force && editor.querySelector("select")?.disabled) return;
  const effective = library.models.find(m => m.id === library.effective);
  const effectiveName = effective?.name || library.effective_name || library.effective;
  const signature = JSON.stringify([library.models, library.selected, library.effective,
    library.effective_name, library.effective_noo, library.reboot_required, t("heading")]);
  if (!force && editor.dataset.signature === signature) return;
  editor.dataset.signature = signature;
  editor.replaceChildren();
  editor.append(text("p", `${t("current")} ${effectiveName} · ${t((effective?.noo ?? library.effective_noo) ? "noo" : "no_noo")}`));
  const label = text("label", t("next"));
  const select = document.createElement("select");
  select.setAttribute("aria-label", t("next"));
  for (const model of library.models) {
    const option = text("option", `${model.name} · ${t(model.noo ? "noo" : "no_noo")}`);
    option.value = model.id;
    select.append(option);
  }
  select.value = library.selected;
  label.append(select);
  select.addEventListener("change", async () => {
    select.disabled = true;
    if (!await action("select", select.value)) renderLibrary(library, true);
    select.disabled = false;
  });
  editor.append(label, text("p", t("help")), text("p", t("shared")));
  if (library.reboot_required) editor.append(text("p", t("saved")));
}
