"use strict";

// What to send from a paused scene (WIP-FR 2026-12-25): the minutes around it, or the whole drive. One radio list in the
// "Upload Logs" dialog, each with its size, so choosing costs no extra step and nobody sends a gigabyte unawares.

// range: { id, title, detail, size, label, notes }
export function uploadRangesHtml(ranges, selected, { escapeHtml, getUIText } = {}) {
  const rows = ranges.map((range) => `<label class="app-dialog__range">
      <input type="radio" name="uploadRange" value="${escapeHtml(range.id)}"${range.id === selected ? " checked" : ""}>
      <span class="app-dialog__rangeCopy">
        <strong>${escapeHtml(range.title)}</strong>
        <span>${escapeHtml(range.detail)}</span>
      </span>
      <strong class="app-dialog__rangeSize">${escapeHtml(range.size)}</strong>
    </label>`).join("");
  return `<div class="app-dialog__ranges" role="radiogroup" aria-label="${escapeHtml(getUIText("upload_range", "What to send"))}">${rows}</div>`   // no line break in between: the dialog shows them
    + `<div data-upload-range-info aria-live="polite">${uploadRangeInfoHtml(ranges.find((range) => range.id === selected), { escapeHtml })}</div>`;
}

// The time it covers, and what to know before sending it.
export function uploadRangeInfoHtml(range, { escapeHtml }) {
  return [["app-dialog__rangeWhen", range?.label], ...(range?.notes ?? []).map((note) => ["app-dialog__rangeNote", note])]
    .filter(([, line]) => line)
    .map(([name, line]) => `<p class="${name}">${escapeHtml(line)}</p>`).join("");
}

// Follows the choice and returns a reader for it.
export function bindUploadRanges(root, ranges, selected, { escapeHtml }) {
  let current = selected;
  const info = root?.querySelector?.("[data-upload-range-info]");
  root?.querySelectorAll?.('input[name="uploadRange"]').forEach((input) => {
    input.addEventListener("change", () => {
      if (!input.checked) return;
      current = input.value;
      if (info) info.innerHTML = uploadRangeInfoHtml(ranges.find((range) => range.id === current), { escapeHtml });
    });
  });
  return () => current;
}
