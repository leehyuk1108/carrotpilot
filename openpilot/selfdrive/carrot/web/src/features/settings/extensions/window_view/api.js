export const WINDOW_VIEW_ENDPOINT = "/api/window_view";
export const WINDOW_VIEW_AREA_ENDPOINT = `${WINDOW_VIEW_ENDPOINT}/area`;
export const WINDOW_VIEW_PHOTO_ENDPOINT = `${WINDOW_VIEW_ENDPOINT}/photo`;

async function request(endpoint, options, target) {
  const response = await target.fetch(endpoint, { cache: "no-store", ...options });
  if (response.ok) return response;
  const payload = await response.json().catch(() => ({}));
  const error = new Error(String(payload?.error || response.statusText || "request failed"));
  error.code = String(payload?.error_code || "");
  throw error;
}

/** { area: { left, right } | null, usual: { "WxH": { left, right } }, lenses: { "WxH": [focal, bend] } } */
export async function loadWindowView({ signal } = {}, target = globalThis) {
  return (await request(WINDOW_VIEW_ENDPOINT, { signal }, target)).json();
}

/** area: { left, right }, or null for the usual one */
export async function saveWindowArea(area, target = globalThis) {
  const body = JSON.stringify(area ? { left: area.left, right: area.right } : { reset: true });
  const headers = { "Content-Type": "application/json" };
  return (await request(WINDOW_VIEW_AREA_ENDPOINT, { method: "POST", headers, body }, target)).json();
}

/** A picture of the driver camera now, the size its corners are counted in, and how much brighter it has been made */
export async function takeWindowPhoto({ signal } = {}, target = globalThis) {
  const response = await request(WINDOW_VIEW_PHOTO_ENDPOINT, { method: "POST", signal }, target);
  const size = String(response.headers.get("X-Camera-Size") || "").split("x").map(Number);
  if (size.length !== 2 || !size.every((side) => side > 0)) throw new Error("no camera size");
  return { blob: await response.blob(), size, gain: Number(response.headers.get("X-Camera-Gain")) || 1 };
}
