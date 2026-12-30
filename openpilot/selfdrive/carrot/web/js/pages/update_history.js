"use strict";

// Tools › Update and Jetson: when the comma and its Jetson were last updated, and what each update brought.
// The time comes with values that the page reads anyway. The list is only asked for when somebody opens it.

const updateHistories = {
  comma: { api: "/api/tools/update_history", id: "updateHistory", time: null, open: false, updates: null, of: null, state: "" },
  jetson: { api: "/api/jetson/setup/history", id: "jetsonHistory", time: null, open: false, updates: null, of: null, state: "" },
};

function updateHistoryText(key, fallback = "", vars = null) {
  return getUIText(`update_history_${key}`, fallback, vars);
}

function updateHistoryDate(seconds) {
  const date = new Date(Number(seconds) * 1000);
  const year = date.getFullYear() === new Date().getFullYear() ? {} : { year: "numeric" };
  const language = typeof LANG === "string" && LANG ? LANG : "ko";
  return new Intl.DateTimeFormat(language === "zh" ? "zh-CN" : language, { ...year, month: "long", day: "numeric", hour: "2-digit", minute: "2-digit", hourCycle: "h23" }).format(date);
}

function updateHistoryElement(tag, className, words) {
  const element = document.createElement(tag);
  if (className) element.className = className;
  if (words) element.textContent = words;
  return element;
}

/* What one update brought: the notes for drivers, and one line for what has none. */
function updateHistoryLines(update, name) {
  const text = updateHistoryText;
  const notes = update.notes;
  const korean = typeof LANG === "undefined" || !LANG || LANG === "ko";
  const lines = (notes?.items || []).map((item) => String((korean ? item.ko : item.en) || item.ko || item.en || "").trim()).filter(Boolean);
  const rest = [];
  if (notes?.more_items) rest.push(getUIText("tools_update_notes_more", "and {count} more", { count: notes.more_items }));
  if (notes?.undescribed_count) rest.push(getUIText("tools_update_notes_undescribed", "{count} changes without a description", { count: notes.undescribed_count }));
  if (notes?.truncated) rest.push(text("many", "and more"));
  if (update.branch) rest.unshift(text("branch", "Changed to the branch {branch}", { branch: update.branch }));
  else if (!update.from) rest.push(name === "comma" ? text("first", "First installation") : text("unknown_before", "The version before it is not known"));
  else if (!notes) rest.push(text("unknown", "What changed is not known here"));
  else if (!notes.commits) rest.push(name === "comma" ? text("back", "Went back to an earlier version") : text("shared", "Nothing new on the Jetson's screens"));
  else if (!lines.length && !rest.length) rest.push(text("small", "Small changes only"));
  return { lines, rest };
}

function updateHistoryItem(update, name, open) {
  const item = updateHistoryElement("details", "update-history__item");
  item.open = open;
  const head = updateHistoryElement("summary", "update-history__head");
  head.append(updateHistoryElement("strong", "", updateHistoryDate(update.time)),
    updateHistoryElement("span", "update-history__version", [update.from, update.to].filter(Boolean).map((version) => version.slice(0, 7)).join(" → ")));
  item.append(head);
  const { lines, rest } = updateHistoryLines(update, name);
  if (lines.length) {
    const list = updateHistoryElement("ul", "update-history__notes");
    list.append(...lines.map((line) => updateHistoryElement("li", "", line)));
    item.append(list);
  }
  if (rest.length) item.append(updateHistoryElement("p", "update-history__rest", rest.join(" · ")));
  return item;
}

function renderUpdateHistory(name) {
  const history = updateHistories[name];
  const row = document.getElementById(`${history.id}Row`);
  if (!row) return;
  row.hidden = !history.time;
  document.getElementById(`${history.id}Label`).textContent = updateHistoryText("title", "Update history");
  document.getElementById(`${history.id}Sub`).textContent = history.time ? updateHistoryText("last", "Last update {time}", { time: updateHistoryDate(history.time) }) : "";
  row.setAttribute("aria-expanded", String(history.open && !row.hidden));
  const panel = document.getElementById(`${history.id}Panel`);
  panel.hidden = !history.open || row.hidden;
  if (panel.hidden) return;
  // Building it again would close what was opened.
  const signature = JSON.stringify([history.updates, history.state, typeof LANG === "string" ? LANG : ""]);
  if (panel.dataset.signature === signature) return;
  panel.dataset.signature = signature;
  const updates = history.updates || [];
  if (updates.length) panel.replaceChildren(...updates.map((update, index) => updateHistoryItem(update, name, index === 0)));
  else panel.replaceChildren(updateHistoryElement("p", "", history.state === "error" ? updateHistoryText("error", "The history could not be read")
    : history.state === "done" ? updateHistoryText("none", "No updates yet") : updateHistoryText("loading", "Loading")));
}

async function loadUpdateHistory(name) {
  const history = updateHistories[name];
  const of = history.time;
  if (!history.open || history.state === "loading" || (history.state === "done" && history.of === of && !history.gaps)) return;
  history.state = "loading";
  renderUpdateHistory(name);
  try {
    history.updates = (await getJson(history.api)).updates || [];
    history.of = of;
    history.gaps = history.updates.some((update) => update.from && !update.notes);  // Git may have been busy: asked again at the next opening.
    history.state = "done";
  } catch {
    history.state = "error";
  }
  renderUpdateHistory(name);
  if (history.state === "done" && history.time !== of) loadUpdateHistory(name);  // One more came in meanwhile.
}

/* time: seconds, of the newest update. The list is read again when it changes. */
function setUpdateHistoryTime(name, time) {
  const history = updateHistories[name];
  history.time = Number(time) || null;
  renderUpdateHistory(name);
  if (history.state === "done" && history.of !== history.time) loadUpdateHistory(name);
}

function bindUpdateHistory() {
  for (const [name, history] of Object.entries(updateHistories)) {
    const row = document.getElementById(`${history.id}Row`);
    if (!row) continue;
    row.onclick = () => {
      history.open = !history.open;
      renderUpdateHistory(name);
      loadUpdateHistory(name);
    };
  }
  window.addEventListener("carrot:languagechange", () => Object.keys(updateHistories).forEach(renderUpdateHistory));
}

bindUpdateHistory();
