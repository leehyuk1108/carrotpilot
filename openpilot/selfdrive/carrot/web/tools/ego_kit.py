"""What gen_ego_traverse.py and gen_ego_bolt.py have in common: cameras like those of photographs, painting, wheels that can turn, and the
file. x ahead, y left, z up, metres, from the ground under the middle. (needs numpy, scipy, Pillow and clang++)

ego_x_mesh.bin: 'HLM1', the length of the header (uint32), the header (JSON: unit, length, width, height, skin, glow, quick, stamp, parts)
and the data that the header points into. A part has a lamp (None: the whole car, or a wheel) and pos (int16 x4, times unit), nrm (int8 x4
/ 127), uv (uint16 x2 / 65535, from the pictures' top left), shine (uint8 / 255) and idx (uint16 x3 per triangle).
ego_x_skin.jpg: its colours, light and shade included. ego_x_glow.png: what its lamps add; a part with a lamp is the triangles where it is.
Of the lamps in front (head) it is no colour: red is what shines with the running lights, green what the low beam adds, blue the high beam."""
import hashlib
import json

import numpy as np
import ego_shape
from PIL import Image, ImageDraw
from scipy import ndimage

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


def bright(level):
  """What drawing() paints a lamp's part with that is so bright, 0..1; three() reads it."""
  return 255, 255, 255, round(255 * level)


def three(size, sigma, *lamps):
  """The lamps in front for the glow: shapes for the running lights, those that the low beam adds and those of the high beam."""
  return np.stack([ndimage.gaussian_filter(np.asarray(drawing(size, 1, shapes))[..., 3] / 255., sigma) for shapes in lamps], -1)


def lens(box, ring):
  """A round lamp that is on: its lens, a dark gap and a thin bright ring. box: the lens; ring: how far out the ring goes, of its size"""
  (x0, y0), (x1, y1) = box
  grown = lambda k: [(x0 - (x1 - x0) * k, y0 - (y1 - y0) * k), (x1 + (x1 - x0) * k, y1 + (y1 - y0) * k)]
  return [('dot', grown(ring), bright(.7)), ('dot', grown(ring * .55), bright(.1)), ('dot', box, bright(1.))]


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
  v, f = np.concatenate(v), np.concatenate(f)
  f = f[np.linalg.norm(np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]), axis=1) > 1e-9]      # but for those without a face, at the axle
  return v, np.concatenate(n), np.concatenate(uv), f if side > 0 else f[:, ::-1]      # all are seen from outside: the web draws no others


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


def wheels_in(skin, known, corner, face, tread):
  """Puts the wheels' picture at that corner of the skin, and right of it a smaller one of them turning fast. Returns the boxes (0..1) of the
  face and the tread, and how to go from a place in the first to that in the second: (scale, dx, dy)."""
  size, w, h = len(skin), len(face), len(face) + 6 + len(tread)
  sheets = []
  for a, b in ((face, tread), (spun(face), np.broadcast_to(tread.mean(1, keepdims=True), tread.shape))):
    sheet = np.full((h + 8, w + 8, 3), .12)
    sheet[4:4 + w, 4:4 + w], sheet[h + 4 - len(b):h + 4, 4:4 + w] = a, b
    sheets.append(sheet)
  sheets[1] = np.asarray(Image.fromarray(np.uint8(sheets[1] * 255)).resize(((w + 8) // 2, (h + 8) // 2), Image.Resampling.BOX)).astype(float) / 255.
  x, y = corner
  qx, qy = x + w + 12, y
  for sheet, (a, b) in zip(sheets, ((x, y), (qx, qy)), strict=True):
    box = slice(b, b + sheet.shape[0]), slice(a, a + sheet.shape[1])
    skin[box], known[box] = sheet, True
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


def full(half, middle):
  """Both sides of what is drawn up to the middle."""
  half = [p for p in half if p[0] < middle]
  return half + [(2 * middle - x, y) for x, y in half[::-1]]


def mirrored(shapes, middle):
  return shapes + [(kind, [(2 * middle - x, y) for x, y in p], *more) for kind, p, *more in shapes]


def bowtie(x, y, w, h, colour):
  p = [(-.42, -.22), (-.17, -.22), (-.15, -.5), (.17, -.5), (.15, -.22), (.5, -.22), (.42, .22), (.17, .22), (.15, .5), (-.17, .5), (-.15, .22), (-.5, .22)]
  return ('poly', [(x + a * w, y + b * h) for a, b in p], colour)


def sample(sheet, x, y):
  return np.stack([ndimage.map_coordinates(sheet[..., i], [y, x], order=1, mode='nearest') for i in range(sheet.shape[-1])], -1)


def tread_picture(w, h):
  shapes = [('poly', [(0, 0), (w, 0), (w, h), (0, h)], (33, 34, 37))]
  shapes += [('line', [(x, 0), (x + 5, h * .28)], (17, 18, 20), 2.5) for x in range(0, w, 11)] + [('line', [(x, h), (x + 5, h * .72)], (17, 18, 20),
    2.5) for x in range(5, w, 11)]
  shapes += [('line', [(0, h * y), (w, h * y)], (14, 15, 17), h * .06) for y in (.30, .50, .70)]
  return np.asarray(drawing((w, h), 4, shapes).convert('RGB')).astype(float) / 255.


NIGHT = .86                                       # what the clusters draw the skin with: what is painted on shall look as it is drawn
WHEEL_PX, TREAD_PX = 330, 26                      # how large the wheels' picture is in the skin


def white(n, sky):
  """White paint: what it mirrors of a bright sky, a dark horizon and the ground. sky: how much of it is free"""
  up = np.interp(n[:, 2], [-1., -.5, -.22, -.06, .03, .16, .35, .6, .85, 1.], [104., 126., 143., 156., 164., 184., 197., 211., 226., 231.])
  up += 14. * soft(np.abs(n[:, 0]), .3, .8) * (1. - soft(n[:, 2], .1, .55))
  up *= .42 + .58 * sky**.8
  return np.clip(up[:, None] + (-6., 0., 8.), 0., 255.) / 255.


class Skin:
  """The colours (0..1), the light of the lamps and the shine of some places, painted over and over."""

  def __init__(self, colour, sky):
    self.colour, self.sky, self.glow, self.shine = colour, sky, np.zeros_like(colour), np.full(len(colour), .42)

  def lay(self, colour, much, shine=.12, shaded=True):
    """much: 0..1. shaded: it is as it is drawn in the open; else as the paint is."""
    much = np.clip(np.broadcast_to(np.asarray(much, float), len(self.sky)), 0., 1.)
    colour = np.asarray(colour) * ((.5 + .5 * self.sky)[:, None] / NIGHT if shaded else 1.)
    self.colour += (colour - self.colour) * much[:, None]
    self.shine = np.where(much > .5, shine, self.shine)

  def blend(self, layers, shine=.12, shaded=True):
    """Several (colour, much) that take turns where their edges meet: together at most 1."""
    much = np.sum([m for _, m in layers], 0)
    self.lay(np.sum([c * m[:, None] for c, m in layers], 0) / np.maximum(much, 1e-6)[:, None], much, shine, shaded)

  def light(self, glow):
    self.glow = np.maximum(self.glow, glow)

  def pictures(self, p, views, shine):
    """views: (what gives the pixels of places, (what is drawn there, what its lamps add, (its left, its top, pixels per pixel)), how much)"""
    layers, light = [], np.zeros((len(p), 3))
    for camera, (sheet, lit, (x0, y0, k)), much in views:
      here, layer, alpha = np.flatnonzero(much > 0.), np.zeros((len(p), 3)), np.zeros(len(p))
      x, y = ((camera(p[here])[0] - (x0, y0)) / k).T
      c = sample(sheet, x, y)
      layer[here], alpha[here] = c[:, :3], c[:, 3] * much[here]
      layers.append((layer, alpha))
      light[here] = np.maximum(light[here], sample(lit, x, y) * much[here, None])
    self.blend(layers, shine)
    self.light(light)


def model(out, name, shape, box, paint, sizes, wheels, wheel_picture, lamps, size=2048, h=.0125, off=.0008):
  """Writes ego_<name>_mesh.bin, _skin.jpg and _glow.png. paint(places, facing, sky) returns a Skin, lamps(x, y, z) which triangles are whose
  if they are lit."""
  hubs, wheel_y, hub_z, radius, rim, width = wheels
  v, f = ego_shape.surface(shape, box, h)
  many = len(f)
  v, f = ego_shape.fewer(v, f, off)
  v[:, 1] = np.where(v[:, 1] < .003, 0., v[:, 1])
  v, f = ego_shape.whole(v, f)
  n = ego_shape.gradient(shape, v)
  n /= np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None]
  print(f'{2 * many} -> {len(f)} triangles')
  # what is black all over needs no picture: under the car and in its wheel houses
  middle, facing = v[f].mean(1), n[f].mean(1)
  hub = np.min([np.hypot(middle[:, 0] - x, middle[:, 2] - hub_z) for x in hubs], 0)
  bare = (hub < radius + .12) & (np.abs(middle[:, 1]) < wheel_y - .10) | (facing[:, 2] < -.75) & (middle[:, 2] < .45)
  shown = f[~bare]
  face, tread = wheel_picture(WHEEL_PX), tread_picture(WHEEL_PX, TREAD_PX)
  w, tall = WHEEL_PX + 8, WHEEL_PX + 6 + TREAD_PX + 8
  corners, spots, tris, (bx, by) = ego_shape.atlas(v, shown, n, size, np.array([1.05, 1.35, 1., 1., .85, .5]), (w + w // 2 + 4, tall))
  y, x, p, _ = ego_shape.texels(v, spots, tris, corners, size)
  p, facing, sky = ego_shape.shaded(shape, p)
  painted = paint(p, facing, sky)
  skin, glow, known, shine = np.zeros((size, size, 3)), np.zeros((size, size, 3)), np.zeros((size, size), bool), np.zeros((size, size))
  skin[y, x], glow[y, x], known[y, x], shine[y, x] = painted.colour, painted.glow, True, painted.shine
  places, quick = wheels_in(skin, known, (bx, by), face, tread)
  for picture in (skin, glow):
    around(picture, known, 6)
  black = np.array([bx + w + 6, by + tall // 2 + 12])
  skin[black[1] - 4:black[1] + 5, black[0] - 4:black[0] + 5] = .035
  picture, lamp = out / f'ego_{name}_skin.jpg', out / f'ego_{name}_glow.png'
  Image.fromarray(np.uint8(np.round(np.clip(skin, 0, 1) * 255))).save(picture, quality=91, subsampling=0, optimize=True)
  Image.fromarray(np.uint8(np.round(np.clip(glow, 0, 1) * 255))).save(lamp, optimize=True)

  at = np.clip(spots.astype(int), 0, size - 1)
  rest, index = np.unique(f[bare], return_inverse=True)
  body = {'v': np.concatenate([v[corners], v[rest]]), 'n': np.concatenate([n[corners], n[rest]]),
          'uv': np.concatenate([spots, np.tile(black + .5, (len(rest), 1))]) / size, 'shine': np.concatenate([shine[at[:, 1], at[:, 0]], np.zeros(len(rest))])}
  parts = [{**body, 'name': 'body', 'f': np.concatenate([tris, index.reshape(-1, 3) + len(corners)])}]
  steps = np.array([(a, b, 8 - a - b) for a in range(9) for b in range(9 - a)]) / 8
  at = np.clip(np.einsum('kc,tcd->tkd', steps, spots[tris]).astype(int), 0, size - 1)
  lit = glow.max(2)[at[..., 1], at[..., 0]].max(1) > .03
  for lamp_name, mine in lamps(*v[shown].mean(1).T).items():
    parts.append({**body, 'name': lamp_name, 'lamp': lamp_name, 'shine': np.zeros(len(body['v'])), 'f': tris[lit & mine]})      # only its own light
  parts += wheel_parts(hubs, wheel_y, hub_z, radius, rim, width, places)
  listed = write(out / f'ego_{name}_mesh.bin', {**sizes, 'skin': picture.name, 'glow': lamp.name, 'quick': quick, 'stamp': stamp(picture, lamp)}, parts)
  print({p['name']: p['triangles'] for p in listed}, *((q.name, q.stat().st_size) for q in sorted(out.glob(f'ego_{name}_[msg]*'))))
