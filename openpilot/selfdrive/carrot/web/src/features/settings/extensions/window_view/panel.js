import { loadWindowView, saveWindowArea, takeWindowPhoto } from "./api.js";
import { drawSight, outlineOf, sightOf } from "./sight.js";

const SIDES = Object.freeze(["left", "right"]);
const ZOOM = 1.8; // half of the picture fills the stage: a window is small in it, and a phone too
const PREVIEW_WIDTH = 460;
const STEP = 0.003;
const KEYS = Object.freeze({ ArrowLeft: [-STEP, 0], ArrowRight: [STEP, 0], ArrowUp: [0, -STEP], ArrowDown: [0, STEP] });

function text(key, fallback) {
  return typeof globalThis.getUIText === "function" ? globalThis.getUIText(key, fallback) : fallback;
}

function toast(message, options) {
  globalThis.showAppToast?.(message, options);
}

export function copyArea(area) {
  return { left: area.left.map((point) => [...point]), right: area.right.map((point) => [...point]) };
}

export function movedCorner([x, y], dx, dy) {
  const fit = (value) => Math.round(Math.min(1, Math.max(0, value)) * 10000) / 10000;
  return [fit(x + dx), fit(y + dy)];
}

/** The car's left is on the right of the picture: the camera looks back. */
export function stageOffset(side) {
  return side === "left" ? 1 - 1 / ZOOM : 0;
}

/** What to start from: what is saved, one side at a time, else the usual windows of this camera */
export function startingArea(saved, usual) {
  return copyArea({ left: saved?.left || usual.left, right: saved?.right || usual.right });
}

function element(tag, className, parent, content) {
  const node = globalThis.document.createElement(tag);
  if (className) node.className = className;
  if (content !== undefined) node.textContent = content;
  parent?.appendChild(node);
  return node;
}

function button(className, parent, label, onClick) {
  const node = element("button", className, parent, label);
  node.type = "button";
  node.addEventListener("click", onClick);
  return node;
}

async function pixelsOf(blob) {
  const bitmap = await globalThis.createImageBitmap(blob);
  const canvas = element("canvas");
  canvas.width = bitmap.width;
  canvas.height = bitmap.height;
  const context = canvas.getContext("2d", { willReadFrequently: true });
  context.drawImage(bitmap, 0, 0);
  bitmap.close?.();
  return { canvas, pixels: context.getImageData(0, 0, canvas.width, canvas.height) };
}

export function mountWindowAreaPanel({ setting, lifecycle }) {
  const section = element("section", "setting-section-block window-area");
  const card = element("div", "setting-group-card window-area__card", section);
  element("strong", "window-area__title", card, text("window_area_title", "Window area"));
  element("p", "window-area__hint", card, text("window_area_hint", "Take a picture of the inside, then drag the four dots to the window's corners."));
  const tabs = element("div", "window-area__tabs", card);
  const stage = element("div", "window-area__stage", card);
  const sheet = element("div", "window-area__sheet", stage);
  const lines = globalThis.document.createElementNS("http://www.w3.org/2000/svg", "svg");
  lines.setAttribute("viewBox", "0 0 1 1");
  lines.setAttribute("preserveAspectRatio", "none");
  const [shownLine, windowLine] = ["window-area__shown", "window-area__window"].map((className) => {
    const line = globalThis.document.createElementNS("http://www.w3.org/2000/svg", "polygon");
    line.setAttribute("class", className);
    lines.appendChild(line);
    return line;
  });
  const empty = element("p", "window-area__empty", stage, text("window_area_empty", "No picture yet"));
  element("p", "window-area__label", card, text("window_area_preview", "On the monitor it looks like this"));
  const preview = element("canvas", "window-area__preview", card);
  const actions = element("div", "window-area__actions", card);

  const state = { side: "left", saved: null, usual: null, lenses: null, area: null, size: null, photo: null, busy: false, dirty: false, frame: 0 };

  const tabButtons = SIDES.map((side) => button("smallBtn window-area__tab", tabs,
    side === "left" ? text("window_area_left", "Left window") : text("window_area_right", "Right window"), () => {
      state.side = side;
      render();
    }));
  const photoButton = button("smallBtn", actions, "", takePhoto);
  const resetButton = button("smallBtn", actions, text("window_area_reset", "Usual area"), () => {
    if (!state.area) return;
    state.area = copyArea(state.usual[state.size.join("x")]);
    state.dirty = true;
    render();
  });
  const saveButton = button("smallBtn btn--filled", actions, text("window_area_save", "Save"), save);
  element("p", "window-area__note", card, text("window_area_note",
    "In a parked car the driver camera comes on for a few seconds. The picture is not kept."));

  const handles = [0, 1, 2, 3].map((index) => {
    const handle = button("window-area__handle", sheet, "", () => {});
    const names = ["window_area_corner_tl", "window_area_corner_tr", "window_area_corner_br", "window_area_corner_bl"];
    handle.setAttribute("aria-label", text(names[index], ["Top left", "Top right", "Bottom right", "Bottom left"][index]));
    let last = null;
    const move = (dx, dy) => {
      state.area[state.side][index] = movedCorner(state.area[state.side][index], dx, dy);
      state.dirty = true;
      render();
    };
    handle.addEventListener("pointerdown", (event) => {
      last = [event.clientX, event.clientY];
      handle.setPointerCapture(event.pointerId);
      event.preventDefault();
      handle.focus({ preventScroll: true });
    });
    handle.addEventListener("pointermove", (event) => {
      if (!last || !state.area) return;
      const bounds = sheet.getBoundingClientRect();
      const [dx, dy] = [(event.clientX - last[0]) / Math.max(1, bounds.width), (event.clientY - last[1]) / Math.max(1, bounds.height)];
      last = [event.clientX, event.clientY];
      move(dx, dy);
    });
    const end = () => { last = null; };
    handle.addEventListener("pointerup", end);
    handle.addEventListener("pointercancel", end);
    handle.addEventListener("keydown", (event) => {
      if (!KEYS[event.key] || !state.area) return;
      event.preventDefault();
      move(...KEYS[event.key]);
    });
    return handle;
  });

  function drawPreview() {
    state.frame = 0;
    if (!state.photo || lifecycle.destroyed) return;
    const lens = state.lenses[state.size.join("x")];
    const sight = sightOf(state.area[state.side], state.size, lens);
    preview.width = PREVIEW_WIDTH;
    preview.height = Math.round(PREVIEW_WIDTH / sight.aspect);
    const context = preview.getContext("2d");
    context.putImageData(drawSight(
      state.photo.pixels, context.createImageData(preview.width, preview.height), state.area[state.side], sight, state.size, lens,
      state.photo.gain,
    ), 0, 0);
  }

  function render() {
    const ready = Boolean(state.photo && state.area);
    section.dataset.ready = String(ready);
    tabButtons.forEach((tab, index) => tab.setAttribute("aria-pressed", String(SIDES[index] === state.side)));
    empty.hidden = ready;
    preview.hidden = !ready;
    preview.previousElementSibling.hidden = !ready;
    photoButton.textContent = state.busy ? text("window_area_taking", "Taking a picture...")
      : ready ? text("window_area_photo_again", "Take it again") : text("window_area_photo", "Take a picture");
    photoButton.classList.toggle("btn--filled", !ready);
    photoButton.disabled = state.busy || !state.usual;
    resetButton.disabled = !ready;
    saveButton.disabled = !ready || !state.dirty;
    if (!ready) return;
    sheet.style.width = `${ZOOM * 100}%`;
    sheet.style.transform = `translateX(${-stageOffset(state.side) * 100}%)`;
    stage.style.aspectRatio = String(state.size[0] / ZOOM / state.size[1]);
    const corners = state.area[state.side];
    handles.forEach((handle, index) => {
      handle.style.left = `${corners[index][0] * 100}%`;
      handle.style.top = `${corners[index][1] * 100}%`;
    });
    const points = (list) => list.map(([x, y]) => `${x.toFixed(4)},${y.toFixed(4)}`).join(" ");
    const lens = state.lenses[state.size.join("x")];
    windowLine.setAttribute("points", points(corners));
    shownLine.setAttribute("points", points(outlineOf(sightOf(corners, state.size, lens), state.size, lens)));
    if (!state.frame) state.frame = globalThis.requestAnimationFrame(drawPreview);
  }

  async function takePhoto() {
    if (state.busy) return;
    state.busy = true;
    render();
    try {
      const { blob, size, gain } = await takeWindowPhoto({ signal: lifecycle.signal });
      const usual = state.usual[size.join("x")];
      if (!usual || !state.lenses[size.join("x")]) throw new Error("unknown camera");
      const photo = { ...await pixelsOf(blob), gain };
      if (lifecycle.destroyed) return;
      state.photo?.canvas.remove();
      photo.canvas.className = "window-area__photo";
      sheet.prepend(photo.canvas, lines);
      state.photo = photo;
      state.size = size;
      state.area = state.area || startingArea(state.saved, usual);
    } catch (error) {
      if (lifecycle.destroyed || error?.name === "AbortError") return;
      toast(error?.code === "window_view_busy" ? text("window_area_busy", "A picture is already being taken")
        : text("window_area_photo_failed", "The driver camera gave no picture. Try again in a moment."), { tone: "error" });
    } finally {
      state.busy = false;
      if (!lifecycle.destroyed) render();
    }
  }

  async function save() {
    if (!state.area || !state.dirty) return;
    const area = copyArea(state.area);
    saveButton.disabled = true;
    try {
      const usual = JSON.stringify(state.usual[state.size.join("x")]) === JSON.stringify(area);
      state.saved = (await saveWindowArea(usual ? null : area)).area;
      state.dirty = JSON.stringify(area) !== JSON.stringify(state.area); // moved again while it was being saved
      toast(text("window_area_saved", "Window area saved"));
    } catch (error) {
      toast(error?.code === "window_view_area" ? text("window_area_no_window", "These four points make no window. Drag them apart onto its corners.")
        : text("window_area_save_failed", "Could not save the window area"), { tone: "error" });
    }
    if (!lifecycle.destroyed) render();
  }

  lifecycle.addCleanup(() => { if (state.frame) globalThis.cancelAnimationFrame(state.frame); });
  (setting.closest(".setting-section-block") || setting).after(section);
  render();
  loadWindowView({ signal: lifecycle.signal }).then((loaded) => {
    Object.assign(state, { saved: loaded.area, usual: loaded.usual, lenses: loaded.lenses });
    if (!lifecycle.destroyed) render();
  }).catch((error) => {
    if (!lifecycle.destroyed && error?.name !== "AbortError") empty.textContent = text("window_area_load_failed", "Could not read the window area");
  });

  return { root: section, destroy() { section.remove(); } };
}
