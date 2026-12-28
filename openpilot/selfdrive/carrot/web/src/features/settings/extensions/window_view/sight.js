/**
 * What the external HUD shows of a window: the same as cluster/cluster_window.py (lens, ray, Sight, sight), so that the preview here is what
 * the monitor will show. Corners are 0..1 of the driver camera's picture; the picture is a fisheye's, and this takes its bending out.
 */
const WIDE_TAN = 1.2;
const SHAPES = Object.freeze([0.7, 2.2]);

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

export function sightOf(corners, size, lens) {
  const rays = corners.map((corner) => rayOf(corner, size, lens));
  const sides = rays.map(([x, , z]) => Math.atan2(x, z));
  const turn = (Math.min(...sides) + Math.max(...sides)) / 2;
  const across = clamp(Math.max(...sides.map((side) => Math.tan(Math.min(1.5, Math.abs(side - turn))))), 0.02, WIDE_TAN);
  const downs = rays.map(([x, y, z]) => clamp(y / Math.max(0.05, z * Math.cos(turn) + x * Math.sin(turn)), -WIDE_TAN, WIDE_TAN));
  const top = Math.min(...downs);
  const bottom = Math.max(...downs);
  let wide = across * 2;
  let high = Math.max(0.04, bottom - top);
  if (wide < high * SHAPES[0]) wide = high * SHAPES[0];
  else if (wide > high * SHAPES[1]) high = wide / SHAPES[1];
  return Object.freeze({ turn, left: -wide / 2, top: (top + bottom - high) / 2, wide, high, aspect: wide / high });
}

/** The pixel of the camera's picture for a point (0..1) of what is shown */
export function pixelAt(sight, across, down, size, [focal, bend]) {
  const x = sight.left + across * sight.wide;
  const y = sight.top + down * sight.high;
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

/** photo, out: { width, height, data (RGBA) }. The infrared lamp's purple is taken away as on the monitor. */
export function drawSight(photo, out, sight, size, lens) {
  const sx = photo.width / size[0];
  const sy = photo.height / size[1];
  const from = photo.data;
  const to = out.data;
  for (let row = 0; row < out.height; row += 1) {
    for (let column = 0; column < out.width; column += 1) {
      const [px, py] = pixelAt(sight, (column + 0.5) / out.width, (row + 0.5) / out.height, size, lens);
      const x = px * sx - 0.5;
      const y = py * sy - 0.5;
      const at = (row * out.width + column) * 4;
      to[at + 3] = 255;
      if (x < 0 || y < 0 || x > photo.width - 1 || y > photo.height - 1) {
        to[at] = to[at + 1] = to[at + 2] = 0;
        continue;
      }
      const x0 = Math.min(photo.width - 2, Math.floor(x));
      const y0 = Math.min(photo.height - 2, Math.floor(y));
      const a = x - x0;
      const b = y - y0;
      const i = (y0 * photo.width + x0) * 4;
      const j = i + photo.width * 4;
      const mix = (n) => (from[i + n] * (1 - a) + from[i + 4 + n] * a) * (1 - b) + (from[j + n] * (1 - a) + from[j + 4 + n] * a) * b;
      const red = mix(0);
      const green = mix(1);
      const blue = mix(2);
      const lamp = Math.max(0, Math.min(red, blue) - green);
      to[at] = red - lamp;
      to[at + 1] = green;
      to[at + 2] = blue - lamp;
    }
  }
  return out;
}
