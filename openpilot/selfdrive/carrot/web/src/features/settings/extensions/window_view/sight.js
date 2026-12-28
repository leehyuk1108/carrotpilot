/**
 * What the external HUD shows of a window: the same as cluster/cluster_window.py (lens, ray, Sight, sight, glass) and the shader of
 * cluster/cluster_window_draw.py, so that the preview here is what the monitor will show. Corners are 0..1 of the driver camera's
 * picture; the picture is a fisheye's, and this takes its bending out.
 */
const WIDE_TAN = 1.5;
const ASPECT = 660 / 372;
const [REAR, FRONT, CLOSER, TALLEST] = [0.45, 0.8, 0.4, 0.8];
const TURN = (75 * Math.PI) / 180;
const leanOf = (size) => ((size[0] === 1928 ? 17 : 15) * Math.PI) / 180;
const CARD_PX = 660;
const DARKEST = 65;
const CARD = Object.freeze([17 / 255, 20 / 255, 27 / 255]);
const WHITE = Object.freeze([0.8, 0.835, 0.89]);

function clamp(value, low, high) {
  return Math.min(high, Math.max(low, value));
}

export function rayOf([x, y], size, [focal, bend]) {
  const right = ((x - 0.5) * size[0]) / focal;
  const down = ((y - 0.5) * size[1]) / focal;
  const out = Math.hypot(right, down);
  let angle = out;
  for (let n = 0; n < 6; n += 1) angle -= (angle * (1 - bend * angle * angle) - out) / (1 - 3 * bend * angle * angle);
  const side = Math.sin(angle) / Math.max(out, 1e-9);
  return [right * side, down * side, Math.cos(angle)];
}

/** Where a turned and leaned camera sees what lies there: tangents right of and below its middle */
function placeOf({ turn, lean }, [right, down, ahead]) {
  const far = Math.max(0.05, ahead * Math.cos(turn) + right * Math.sin(turn));
  const [x, y] = [(right * Math.cos(turn) - ahead * Math.sin(turn)) / far, down / far];
  return [x * Math.cos(lean) + y * Math.sin(lean), y * Math.cos(lean) - x * Math.sin(lean)];
}

export function sightOf(corners, size, lens) {
  const rays = corners.map((corner) => rayOf(corner, size, lens));
  const sides = rays.map(([x, , z]) => Math.atan2(x, z));
  const hand = Math.min(...sides) + Math.max(...sides) >= 0 ? 1 : -1;
  const [turn, lean] = [hand * TURN, hand * leanOf(size)];
  const seen = rays.map((ray) => placeOf({ turn, lean }, ray));
  const [xs, ys] = [0, 1].map((n) => seen.map((point) => clamp(point[n], -WIDE_TAN, WIDE_TAN)).sort((one, other) => one - other));
  const [first, last] = hand > 0 ? [REAR, FRONT] : [FRONT, REAR];
  const [left, right] = [xs[0] + (xs[1] - xs[0]) * first, xs[3] + (xs[2] - xs[3]) * last];
  const [top, bottom] = [ys[0] + (ys[1] - ys[0]) * CLOSER, ys[3] + (ys[2] - ys[3]) * CLOSER];
  const high = Math.max(0.04, (right - left) / ASPECT, (bottom - top) * TALLEST);
  const wide = high * ASPECT;
  return Object.freeze({ turn, lean, left: (left + right - wide) / 2, top: (top + bottom - high) / 2, wide, high, aspect: ASPECT });
}

const NO_SIDE = 0.0025;   // of the card's width, as in cluster/cluster_window.py
/** The four sides of the glass on a card of width x height px: how far a point is within each is a * x + b * y + c */
export function glassOf(corners, size, lens, sight, width, height) {
  const points = corners.map((corner) => {
    const [x, y] = placeOf(sight, rayOf(corner, size, lens));
    return [((x - sight.left) / sight.wide) * width, ((y - sight.top) / sight.high) * height];
  });
  const middle = [0, 1].map((n) => points.reduce((sum, point) => sum + point[n], 0) / points.length), near = width * NO_SIDE;
  return points.map(([x0, y0], n) => {
    const [x1, y1] = points[(n + 1) % points.length];
    const [a, b] = [y0 - y1, x1 - x0];
    const c = -(a * x0 + b * y0);
    const long = Math.hypot(a, b), inside = a * middle[0] + b * middle[1] + c;
    if (long < near || Math.abs(inside) < near * long) return [0, 0, 1e4];     // two corners in one place, or it goes through the middle: no side
    return [a, b, c].map((value) => value / (inside < 0 ? -long : long));
  });
}

const step = (low, high, value) => {
  const t = clamp((value - low) / (high - low), 0, 1);
  return t * t * (3 - 2 * t);
};
const mix = (a, b, t) => a + (b - a) * t;

/** A colour (0..1) as the monitor shows it, on its card: the shader of cluster/cluster_window_draw.py. glass: 0..1. Written to shown */
export function lookOf([r, g, b], gain, glass = 1, shown = [0, 0, 0]) {
  const grain = clamp(gain - 1.1, 0, 1);
  const lamp = Math.max(0, Math.min(r, b) - g);
  const indoors = grain * step(0.15, 0.45, lamp / Math.max(r, b, 0.05));
  const lit = gain * (1 - 0.6 * indoors);
  const [red, green, blue] = [(r - lamp) * lit, g * lit, (b - lamp) * lit];
  const light = red * 0.25 + green * 0.62 + blue * 0.13;
  const colour = mix(0.08, 0.62, step(0.3, 0.75, Math.max(red, green, blue) - Math.min(red, green, blue)) * (1 - indoors));
  const dark = 0.05 + 0.035 * grain;
  let tone = clamp((light - dark) / (1 - dark), 0, 1) ** 0.75;
  tone = mix(tone, step(0, 1, tone), 0.5);
  const through = mix(0.1, 1, glass);
  shown[0] = clamp(mix(CARD[0], mix(CARD[0], WHITE[0], tone) + (red - light) * colour, through), 0, 1);
  shown[1] = clamp(mix(CARD[1], mix(CARD[1], WHITE[1], tone) + (green - light) * colour, through), 0, 1);
  shown[2] = clamp(mix(CARD[2], mix(CARD[2], WHITE[2], tone) + (blue - light) * colour, through), 0, 1);
  return shown;
}

/** The pixel of the camera's picture for a point (0..1) of what is shown */
export function pixelAt(sight, across, down, size, [focal, bend]) {
  const [level, below] = [sight.left + across * sight.wide, sight.top + down * sight.high];
  const x = level * Math.cos(sight.lean) - below * Math.sin(sight.lean);
  const y = level * Math.sin(sight.lean) + below * Math.cos(sight.lean);
  const right = x * Math.cos(sight.turn) + Math.sin(sight.turn);
  const ahead = Math.cos(sight.turn) - x * Math.sin(sight.turn);
  const out = Math.max(Math.hypot(right, y), 1e-9);
  const angle = Math.atan2(out, ahead);
  const scale = (focal * angle * (1 - bend * angle * angle)) / out;
  return [size[0] / 2 + right * scale, size[1] / 2 + y * scale];
}

/** The line around what is shown, 0..1 of the camera's picture: bent, as the picture is */
export function outlineOf(sight, size, lens, steps = 12) {
  const points = [];
  for (const [x0, y0, x1, y1] of [[0, 0, 1, 0], [1, 0, 1, 1], [1, 1, 0, 1], [0, 1, 0, 0]]) {
    for (let n = 0; n < steps; n += 1) {
      const [x, y] = pixelAt(sight, x0 + ((x1 - x0) * n) / steps, y0 + ((y1 - y0) * n) / steps, size, lens);
      points.push([x / size[0], y / size[1]]);
    }
  }
  return points;
}

/** How bright its brightest parts are, 0..255 as the recording has it (tools/jetlink/hud_window.py's Window.light) */
function lightOf(seen) {
  const count = new Uint32Array(256);
  let all = 0;
  for (let at = 0; at < seen.length; at += 3) {
    if (Number.isNaN(seen[at])) continue;
    count[Math.round(16 + 255 * (seen[at] * 0.257 + seen[at + 1] * 0.504 + seen[at + 2] * 0.098))] += 1;
    all += 1;
  }
  let light = 0;
  for (let below = count[0]; light < 255 && below <= all * 0.97; below += count[light]) light += 1;
  return all ? light : 0;
}

/** photo, out: { width, height, data (RGBA) }; brighter: how much the photo has been made so. As on the monitor, whose card is CARD_PX wide. */
export function drawSight(photo, out, corners, sight, size, lens, brighter = 1) {
  const sx = photo.width / size[0];
  const sy = photo.height / size[1];
  const from = photo.data;
  const seen = new Float32Array(out.width * out.height * 3);
  for (let row = 0, at = 0; row < out.height; row += 1) {
    for (let column = 0; column < out.width; column += 1, at += 3) {
      const pixel = pixelAt(sight, (column + 0.5) / out.width, (row + 0.5) / out.height, size, lens);
      const x = pixel[0] * sx - 0.5;
      const y = pixel[1] * sy - 0.5;
      if (x < 0 || y < 0 || x > photo.width - 1 || y > photo.height - 1) {
        seen[at] = NaN;
        continue;
      }
      const x0 = Math.min(photo.width - 2, Math.floor(x));
      const y0 = Math.min(photo.height - 2, Math.floor(y));
      const i = (y0 * photo.width + x0) * 4;
      const j = i + photo.width * 4;
      for (let n = 0; n < 3; n += 1) {
        seen[at + n] = mix(mix(from[i + n], from[i + 4 + n], x - x0), mix(from[j + n], from[j + 4 + n], x - x0), y - y0) / (255 * brighter);
      }
    }
  }
  const gain = 255 / Math.max(DARKEST, lightOf(seen));
  const scale = CARD_PX / out.width;
  const sides = glassOf(corners, size, lens, sight, CARD_PX, out.height * scale);
  const [colour, shown] = [[0, 0, 0], [0, 0, 0]];
  for (let row = 0, at = 0, to = 0; row < out.height; row += 1) {
    for (let column = 0; column < out.width; column += 1, at += 3, to += 4) {
      const there = !Number.isNaN(seen[at]);
      let glass = there ? 1 : 0;
      for (let n = 0; n < 4 && glass > 0; n += 1) {
        const side = sides[n];
        glass *= step(-16, 6, side[0] * (column + 0.5) * scale + side[1] * (row + 0.5) * scale + side[2]);
      }
      for (let n = 0; n < 3; n += 1) colour[n] = there ? seen[at + n] : 0;
      lookOf(colour, gain, glass, shown);
      for (let n = 0; n < 3; n += 1) out.data[to + n] = shown[n] * 255;
      out.data[to + 3] = 255;
    }
  }
  return out;
}
