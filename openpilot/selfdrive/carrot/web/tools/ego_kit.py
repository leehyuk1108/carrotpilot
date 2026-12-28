"""What gen_ego_traverse.py and gen_ego_bolt.py have in common: cameras like those of photographs, moving a mesh until it lies where
they have it, painting onto it, wheels that can turn, and the file. x ahead, y left, z up, metres, from the ground under the middle.
(needs numpy, scipy and Pillow)"""
import hashlib
import json

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.interpolate import RBFInterpolator

UNIT = .0001


def soft(x, a, b):
  t = np.clip((x - a) / (b - a), 0., 1.)
  return t * t * (3. - 2. * t)


class Camera:
  """yaw 0: it looks ahead, 90: to the left; pitch: down; degrees. f, cx, cy: px"""

  def __init__(self, eye, yaw, pitch, f, cx, cy):
    self.eye, self.f, self.c = np.array(eye, float), f, (cx, cy)
    y, p = np.radians([yaw, pitch])
    self.ahead = np.array([np.cos(y) * np.cos(p), np.sin(y) * np.cos(p), -np.sin(p)])
    self.right = np.array([np.sin(y), -np.cos(y), 0.])
    self.up = np.cross(self.right, self.ahead)

  def __call__(self, p):
    """Pixels, and how far away along the view."""
    d = np.asarray(p, float) - self.eye
    z = d @ self.ahead
    return np.stack([self.c[0] + self.f * (d @ self.right) / z, self.c[1] - self.f * (d @ self.up) / z], -1), z


def inside(q):
  """The pixels in a triangle: columns, rows and the share of each corner."""
  (x0, y0), (x1, y1) = np.floor(q.min(0)).astype(int), np.ceil(q.max(0)).astype(int) + 1
  x, y = (a.ravel() for a in np.meshgrid(np.arange(x0, x1), np.arange(y0, y1)))
  (ax, ay), (bx, by), (cx, cy) = q
  area = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
  if abs(area) < 1e-9:
    return x[:0], y[:0], np.zeros((3, 0))
  b = ((x - ax) * (cy - ay) - (cx - ax) * (y - ay)) / area
  c = ((bx - ax) * (y - ay) - (x - ax) * (by - ay)) / area
  share = np.stack([1. - b - c, b, c])
  on = (share > -1e-6).all(0)
  return x[on], y[on], share[:, on]


def places(camera, v, f, box, k=2.):
  """The place on the car behind each k-th pixel of box (x0, y0, x1, y1), NaN: none; and its distance."""
  q, depth = camera(v)
  q = (q - box[:2]) / k
  w, h = int((box[2] - box[0]) / k), int((box[3] - box[1]) / k)
  near, where = np.full((h, w), np.inf), np.full((h, w, 3), np.nan)
  for t in f:
    if depth[t].min() < .2 or q[t].max() < 0:
      continue
    x, y, share = inside(q[t])
    on = (x >= 0) & (y >= 0) & (x < w) & (y < h)
    x, y, share = x[on], y[on], share[:, on]
    z = share.T @ depth[t]
    first = z < near[y, x]
    near[y[first], x[first]], where[y[first], x[first]] = z[first], share[:, first].T @ v[t]
  return where, near


def shifts(camera, v, f, pairs, box, reach=24.):
  """For pairs (there, here) of pixels, the photograph's and the model's: places on the model and how they have to move across the view."""
  k = 2.
  where, _ = places(camera, v, f, box, k)
  known = np.argwhere(np.isfinite(where[..., 0]))
  at, by = [], []
  for (u, w), (a, b) in pairs:
    row = np.array([(b - box[1]) / k, (a - box[0]) / k])
    d = np.linalg.norm(known - row, axis=1)
    i = d.argmin()
    if d[i] * k > reach:
      raise ValueError(f'nothing at {a}, {b}: {d[i] * k:.0f} px')
    p = where[tuple(known[i])]
    z = (p - camera.eye) @ camera.ahead
    at.append(p)
    by.append(((u - a) * camera.right - (w - b) * camera.up / np.dot(camera.up, (0, 0, 1))**2) * z / camera.f)
  return np.array(at), np.array(by)


def field(at, by, weights, smoothing=1.5e-3):
  """One number for each place, from those at `at`; the same on both sides of the car."""
  k = np.array(weights)
  p = np.concatenate([at, at * (1, -1, 1)]) * k
  p, first = np.unique(np.round(p, 3), axis=0, return_index=True)
  return RBFInterpolator(p, np.concatenate([by, by])[first], kernel='linear', smoothing=smoothing), k


def hidden(v, f, back):
  """Triangles that nobody sees: once the car is moved they would come through what lies over them."""
  out, step = np.ones(len(f), bool), .006
  views = [(y, d) for y in ((-80, -40, 0, 40, 80) if back else (100, 140, 180, 220, 260)) for d in (4, 40)] + [(0, 85)]
  for yaw, down in views:
    y, d = np.radians(yaw), np.radians(down)
    ahead = np.array([np.cos(y) * np.cos(d), np.sin(y) * np.cos(d), -np.sin(d)])
    side = np.array([np.sin(y), -np.cos(y), 0.])
    q, deep = np.stack([v @ side, v @ np.cross(side, ahead)], 1), v @ ahead
    q = (q - q.min(0)) / step + 2.
    first = np.full(tuple(np.ceil(q.max(0)).astype(int)[::-1] + 3), np.inf)
    spots = []
    for t in f:
      x, y, share = inside(q[t])
      if not len(x):
        (x, y), share = np.round(q[t].mean(0)).astype(int)[:, None], np.full((3, 1), 1 / 3)
      z = share.T @ deep[t]
      first[y, x] = np.minimum(first[y, x], z)
      spots.append((x, y, z))
    out &= np.array([not (z < first[y, x] + .004).any() for x, y, z in spots])
  return out


def facing(v, f):
  """The triangles, each with its corners in the order that has its front outside: as most of those who see it have it."""
  votes, step = np.zeros(len(f)), .008
  for yaw, down in [(y, 12) for y in range(0, 360, 45)] + [(0, 50), (180, 50), (0, 88)]:
    y, d = np.radians(yaw), np.radians(down)
    ahead = np.array([np.cos(y) * np.cos(d), np.sin(y) * np.cos(d), -np.sin(d)])
    side = np.array([np.sin(y), -np.cos(y), 0.])
    q, deep = np.stack([v @ side, v @ np.cross(side, ahead)], 1), v @ ahead
    q = (q - q.min(0)) / step + 2.
    first, spots = np.full(tuple(np.ceil(q.max(0)).astype(int)[::-1] + 3), np.inf), []
    for t in f:
      x, y, share = inside(q[t])
      z = share.T @ deep[t]
      first[y, x] = np.minimum(first[y, x], z)
      spots.append((x, y, z))
    away = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]) @ ahead
    votes -= np.sign(away) * [(z < first[y, x] + .004).sum() for x, y, z in spots]
  return np.where((votes < 0)[:, None], f[:, ::-1], f)


def normals(v, f):
  _, same = np.unique(np.round(v, 4), axis=0, return_inverse=True)
  same = same.ravel()
  across = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
  n = np.zeros((same.max() + 1, 3))
  for k in range(3):
    np.add.at(n, same[f[:, k]], across)
  return (n / np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None])[same]


def read(path):
  """(header, corners, places in the pictures 0..1, shine, triangles) of the whole car."""
  raw = path.read_bytes()
  size = int(np.frombuffer(raw, '<u4', 1, 4)[0])
  head, data = json.loads(raw[8:8 + size]), raw[8 + size:]
  part = next(p for p in head['parts'] if p['lamp'] is None)
  n = part['vertices']
  return (head, np.frombuffer(data, '<i2', 4 * n, part['pos']).reshape(-1, 4)[:, :3] * head['unit'],
          np.frombuffer(data, '<u2', 2 * n, part['uv']).reshape(-1, 2) / 65535., np.frombuffer(data, np.uint8, n, part['shine']) / 255.,
          np.frombuffer(data, '<u2', 3 * part['triangles'], part['idx']).reshape(-1, 3).astype(int))


def write(path, head, parts):
  """parts: dicts of name, lamp, v, n, uv (0..1), shine, f, and for a wheel hub ([x, y, z], m), radius and whether it steers."""
  data, listed = bytearray(), []

  def put(values):
    data.extend(bytes(-len(data) % 4))
    data.extend(values.tobytes())
    return len(data) - values.nbytes

  for p in parts:
    corners, index = np.unique(p['f'], return_inverse=True)
    none = np.zeros((len(corners), 1))
    listed.append({'name': p['name'], 'lamp': p.get('lamp'), **{name: p[name] for name in ('hub', 'radius', 'steer') if name in p},
                   'vertices': len(corners), 'triangles': len(p['f']),
                   'pos': put(np.round(np.hstack([p['v'][corners] / UNIT, none])).astype('<i2')),
                   'nrm': put(np.round(np.hstack([p['n'][corners] * 127, none])).astype(np.int8)),
                   'uv': put(np.round(np.clip(p['uv'][corners], 0, 1) * 65535).astype('<u2')),
                   'shine': put(np.round(p['shine'][corners] * 255).astype(np.uint8)), 'idx': put(index.astype('<u2'))})
  text = json.dumps({**head, 'unit': UNIT, 'parts': listed}, separators=(',', ':')).encode()
  text += b' ' * (-len(text) % 4)
  path.write_bytes(b'HLM1' + np.array([len(text)], '<u4').tobytes() + text + bytes(data))
  return listed


def stamp(*pictures):
  """For the web: a browser that still holds an older car's pictures shall not lay them onto the new one."""
  return hashlib.sha256(b''.join(path.read_bytes() for path in pictures)).hexdigest()[:8]


def drawing(size, scale, shapes, back=(0, 0, 0, 0)):
  """Shapes on a transparent sheet, smooth at their edges. shapes: (kind, points or box, colour, width)"""
  big = Image.new('RGBA', (size[0] * scale, size[1] * scale), back)
  d = ImageDraw.Draw(big)
  for kind, points, colour, *more in shapes:
    p = [(x * scale, y * scale) for x, y in points]
    colour = tuple(colour) if len(colour) == 4 else (*colour, 255)
    if kind == 'poly':
      d.polygon(p, fill=colour)
    elif kind == 'line':
      d.line(p, fill=colour, width=max(1, round(more[0] * scale)), joint='curve')
    elif kind == 'dot':
      d.ellipse((min(p[0][0], p[1][0]), p[0][1], max(p[0][0], p[1][0]), p[1][1]), fill=colour)
    elif kind == 'round':
      d.rounded_rectangle((*p[0], *p[1]), radius=more[0] * scale, fill=colour)
  return big.convert('RGBa').resize(size, Image.Resampling.BOX).convert('RGBA')


def smooth(sheet, sigma):
  """As much as is lost when it is laid onto the coarser skin; r, g, b, a as 0..1."""
  a = np.asarray(sheet).astype(float) / 255.
  a[..., :3] *= a[..., 3:]
  a = np.stack([ndimage.gaussian_filter(a[..., i], sigma) for i in range(4)], -1)
  a[..., :3] /= np.maximum(a[..., 3:], 1e-4)
  return a


def wheel(hub, radius, rim, width, patch, tread, steps=36):
  """One wheel (its hub's outer face at hub): corners, normals, places and triangles. patch, tread: boxes in the skin (0..1)."""
  side = np.sign(hub[1])
  # how far out of the hub's face, how far from the axle
  outer = [(-.004, 0.), (0., rim * .20), (-.010, rim * .30), (-.022, rim * .80), (-.006, rim * .955), (.004, rim), (.012, rim + (radius - rim) * .45),
    (.004, radius * .955), (-.012, radius * .985)]
  across = [(-.012, radius * .985), (-.030, radius), (-width + .020, radius), (-width + .002, radius * .985), (-width, radius * .90)]
  turn = np.linspace(0, 2 * np.pi, steps + 1)
  c, s = np.cos(turn), np.sin(turn)
  v, n, uv, f = [], [], [], []

  def add(line, flat):
    line = np.array(line)
    along = np.gradient(line, axis=0)
    out = np.stack([along[:, 1], -along[:, 0]], 1)                      # across the outline: (outwards, away from the axle)
    out /= np.linalg.norm(out, axis=1)[:, None]
    first = sum(len(a) for a in v)
    for (off, r), (no, nr) in zip(line, out, strict=True):
      v.append(np.stack([hub[0] + r * c, np.full(steps + 1, hub[1] + side * off), hub[2] + r * s], 1))
      n.append(np.stack([nr * c, np.full(steps + 1, side * no), nr * s], 1))
      if flat:
        x0, y0, x1, y1 = patch
        uv.append(np.stack([(x0 + x1) / 2 - side * (x1 - x0) / 2 * r * c / radius, (y0 + y1) / 2 - (y1 - y0) / 2 * r * s / radius], 1))
      else:
        x0, y0, x1, y1 = tread
        i = np.arange(steps + 1)
        k = 1. - np.abs(i / (steps / 6) % 2. - 1.)                      # to and fro along the strip
        t = (off - line[0, 0]) / (line[-1, 0] - line[0, 0])
        uv.append(np.stack([x0 + (x1 - x0) * k, np.full(steps + 1, y0 + (y1 - y0) * t)], 1))
    for j in range(len(line) - 1):
      a = first + (np.arange(steps) + j * (steps + 1))
      b = a + steps + 1
      f.append(np.concatenate([np.stack([a, a + 1, b + 1], 1), np.stack([a, b + 1, b], 1)]))
  add(outer, True)
  add(across, False)
  return np.concatenate(v), np.concatenate(n), np.concatenate(uv), np.concatenate(f)


def liner(hubs, y, radius, low):
  """Dark discs behind the wheels: one does not see through the car there."""
  v, n, f = [], [], []
  turn = np.linspace(0, 2 * np.pi, 25)[:-1]
  for x, z in hubs:
    for side in (-1, 1):
      first = sum(len(a) for a in v)
      ring = np.stack([x + radius * np.cos(turn), np.full(24, side * y), np.maximum(z + radius * np.sin(turn), low)], 1)
      v.append(np.concatenate([[(x, side * y, z)], ring]))
      n.append(np.tile((0., side, 0.), (25, 1)))
      f.append(first + np.stack([np.zeros(24, int), 1 + np.arange(24), 1 + (np.arange(24) + 1) % 24], 1))
  return np.concatenate(v), np.concatenate(n), np.concatenate(f)


def free_square(taken, w, h, step=4):
  """The upper left corner of w x h pixels that nothing uses."""
  sums = np.pad(taken.astype(np.int64).cumsum(0).cumsum(1), ((1, 0), (1, 0)))
  y, x = np.arange(0, taken.shape[0] - h, step), np.arange(0, taken.shape[1] - w, step)
  used = sums[np.ix_(y + h, x + w)] - sums[np.ix_(y, x + w)] - sums[np.ix_(y + h, x)] + sums[np.ix_(y, x)]
  found = np.argwhere(used == 0)
  if not len(found):
    raise ValueError(f'no room for {w} x {h}, the best has {used.min()} px in use')
  return int(x[found[0, 1]]), int(y[found[0, 0]])


def spun(picture):
  """A wheel's face as one sees it when it turns fast: the same all around, but for a faint rest of its spokes."""
  size = len(picture)
  y, x = np.mgrid[:size, :size] - (size - 1) / 2
  r, a = np.hypot(x, y), np.arctan2(y, x)
  turns = np.linspace(0, 2 * np.pi, 72, endpoint=False)
  mean = np.mean([np.stack([ndimage.map_coordinates(picture[..., i], [r * np.sin(a + t) + (size - 1) / 2, r * np.cos(a + t) + (size - 1) / 2], order=1,
    mode='nearest')
                            for i in range(3)], -1) for t in turns], 0)
  return .88 * mean + .12 * picture


def wheels_on(skin, taken, keep, face, tread):
  """Puts the wheels' picture where the skin has room, and a smaller one of them turning fast. Returns the boxes (0..1) of the face and
  the tread, and how to go from a place in the first to that in the second: (scale, dx, dy)."""
  size, w, h = len(skin), len(face), len(face) + 6 + len(tread)
  sheets = []
  for a, b in ((face, tread), (spun(face), np.broadcast_to(tread.mean(1, keepdims=True), tread.shape))):
    sheet = np.full((h + 8, w + 8, 3), .12)
    sheet[4:4 + w, 4:4 + w], sheet[h + 4 - len(b):h + 4, 4:4 + w] = a, b
    sheets.append(sheet)
  small = np.asarray(Image.fromarray(np.uint8(sheets[1] * 255)).resize(((w + 8) // 2, (h + 8) // 2), Image.Resampling.BOX)).astype(float) / 255.
  at = []
  for sheet in (sheets[0], small):
    x, y = free_square(taken, sheet.shape[1], sheet.shape[0], 2)
    box = slice(y, y + sheet.shape[0]), slice(x, x + sheet.shape[1])
    skin[box], taken[box], keep[box] = sheet, True, True
    at.append((x, y))
  (x, y), (qx, qy) = at
  spots = np.array([[x + 4, y + 4, x + 4 + w, y + 4 + w], [x + 5, y + h + 5 - len(tread), x + 3 + w, y + h + 3]]) / size
  return spots, [.5, (qx - x / 2) / size, (qy - y / 2) / size]


def wheel_parts(hubs, y, z, radius, rim, width, spots):
  """The front wheels, each for itself as it steers, and the rear ones as one."""
  parts = []
  for (x, name), side, side_name in ((axle, side, word) for axle in zip(hubs, ('front', 'rear'), strict=True) for side, word in ((1, 'left'), (-1, 'right'))):
    v, n, uv, f = wheel((x, side * y, z), radius, rim, width, *spots)
    part = {'name': f'wheel {name} {side_name}', 'v': v, 'n': n, 'uv': uv, 'shine': np.full(len(v), .10), 'f': f, 'hub': [x, side * y, z], 'radius': radius,
      'steer': True}
    if name == 'rear':
      part |= {'name': 'wheels rear', 'hub': [x, 0., z], 'steer': False}
      if side < 0:
        one = parts.pop()
        part |= {key: np.concatenate([one[key], part[key]]) for key in ('v', 'n', 'uv', 'shine')} | {'f': np.concatenate([one['f'], f + len(one['v'])])}
    parts.append(part)
  return parts


def around(skin, known, wide):
  """Beside each piece of the picture its rim goes on, for the coarser copies that are drawn from afar."""
  _, (r, c) = ndimage.distance_transform_edt(~known, return_indices=True)
  rim = ~known & ndimage.binary_dilation(known, iterations=wide)
  skin[rim] = skin[r[rim], c[rim]]
