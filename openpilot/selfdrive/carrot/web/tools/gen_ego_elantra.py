#!/usr/bin/env python3
"""Makes the Elantra (Avante) AD of 2015 to 2018 as a light 3D model, from a large one of it (a GLB that is not in here).

  <Blender's python> openpilot/selfdrive/carrot/web/tools/gen_ego_elantra.py Avante-AD-White.glb
(needs bpy for its rays, numpy, scipy, Pillow, trimesh and clang++; about a minute)

The large model has 1.8 million triangles, each part in its own material, and its lamps have pictures of what they look like when they are
lit. Here one smooth surface goes around it (ego_shape), and from each place on that a ray looks at what is there. It brakes and drives with
the same round cell of its outer lamps, and turns with the clear strip below it, so what a lamp adds has a place of its own for each lamp in
the glow picture (ego_kit has one for all of them).
"""
import sys
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path

import bpy  # noqa: F401  (mathutils comes with it)
import ego_shape
import numpy as np
import trimesh
from ego_kit import TREAD_PX, WHEEL_PX, around, soft, stamp, tread_picture, wheel_parts, wheels_in, white, write
from mathutils.bvhtree import BVHTree
from PIL import Image
from scipy import ndimage
from scipy.spatial import cKDTree

OUT = Path(__file__).resolve().parent.parent / 'assets/pretty'
SIZE, GLOW = 2048, 1024
CELL = .008                                       # of the grid that knows how far the surface is
BOX = (-2.36, 0, .02), (2.36, 1.06, 1.50)
ROUND = 1.5                                       # and how round its edges get, cells
GAP = .017                                        # the surface goes over what is narrower than twice this: the joints, the grille
BEHIND, BEFORE = np.array([.93, 0, -.37]), np.array([-.97, 0, -.24])      # how its two ends are looked at, on the clusters and in the web

# --- what its materials look like: (red, green, blue), how much they mirror, how they shine -------------------------------------
PLAIN = {
  'Trim matte black': (43, 45, 50), 'Trim gloss black': (27, 28, 32), 'Gap dark': (30, 32, 36), 'Paint edge shade': (70, 74, 80), 'Rubber': (26, 27, 30),
  'Window frame black': (24, 25, 28), 'Cowl plastic': (40, 42, 47), 'Grille slat black': (17, 18, 20), 'Mirror lower black': (33, 34, 38),
  'Reflex reflector': (122, 16, 26), 'Lens red dark': (52, 9, 15), 'Lamp red idle': (54, 10, 15), 'Lamp bezel black': (25, 26, 30),
  'Glass side tinted': (35, 38, 45), 'Glass screen tinted': (38, 41, 48), 'Defogger line': (38, 41, 48), 'Plate white': (236, 239, 244),
  'Plate ink': (28, 29, 33),
  'Lamp brake': (92, 14, 22), 'Lamp brake edge': (104, 18, 26), 'Lamp brake side': (78, 11, 18), 'Lamp tail inner': (88, 13, 21),
  'Lamp tail inner wide': (88, 13, 21), 'Lamp brake bulb': (104, 40, 42), 'Lamp high mount brake': (104, 14, 20), 'Lamp turn rear bulb': (112, 72, 38),
  'Lamp turn front bulb': (130, 84, 42), 'Lamp low beam': (62, 66, 74), 'Lamp repeater': (128, 131, 136), 'Lamp plate': (190, 192, 194),
}
METAL = {
  'Chrome': 224, 'Chrome lamp': 200, 'Emblem chrome': 122, 'Badge dark chrome': 78, 'Grille surround satin': 206, 'Grille slat satin': 200,
  'Lamp turn front': 74, 'Lamp high beam': 172, 'Lamp position front': 172, 'Lamp high beam bulb': 214, 'Lamp position front bulb': 214, 'Lamp fog': 190,
  'Lamp fog bulb': 226, 'Lamp reverse': 104, 'Lamp turn rear': 62, 'Lamp side reflector': 128, 'Lamp band silver': 208, 'Mirror glass': 176, 'Alloy grey': 176,
  'Alloy side': 142, 'Alloy lip': 200, 'Alloy barrel': 96, 'Alloy bolt seat': 150, 'Wheel nut': 160, 'Hub cap emblem': 206, 'Brake disc': 96, 'Hub': 52,
  'Caliper': 70,
}
SHINE = {'Paint polar white': .42, 'Glass side tinted': .16, 'Glass screen tinted': .16, 'Chrome': .3, 'Emblem chrome': .3, 'Trim gloss black': .3}
SEEN_THROUGH = {'Lens clear': .06, 'Lens red': .30}                       # how much of what is behind them they hide
NOT_ITS_SHAPE = ('Seat charcoal', 'Interior charcoal', 'Wheel shade', 'Exhaust box', 'Exhaust steel')

RED, AMBER, COLD = np.array([1., .10, .08]), np.array([1., .36, .0]), np.array([.92, .97, 1.])
# What each lamp of ego_x_mesh.bin lights up: {material: (colour, how much)}; those that end on L and R are of one side. Of the headlamps red
# is what shines with the running lights, green what the low beam adds and blue the high beam (ego_kit).
LAMPS = {
  'left': {'Lamp brake': (RED * (1., 2.6, 2.4), 1.), 'Lamp brake bulb': (RED * (1., 7., 6.5), 1.), 'Lamp brake edge': (RED, .55), 'Lamp brake side': (RED, .4)},
  'brake': {'Lamp high mount brake': (RED * (1., 3.4, 3.), 1.)},
  'tail': {'Lamp tail inner': (RED, 1.), 'Lamp tail inner wide': (RED, 1.), 'Lamp brake': (RED, .80), 'Lamp brake bulb': (RED, .9),
           'Lamp brake edge': (RED, .5), 'Lamp brake side': (RED, .3), 'Lamp plate': (np.array([1., .97, .9]), .8)},
  'reverse': {'Lamp reverse': (COLD, 1.)},
  'turnLeft': {'Lamp turn rear L': (AMBER, 1.), 'Lamp turn rear bulb L': (AMBER * (1., 1.5, 4.), 1.), 'Lamp turn front L': (AMBER, 1.),
               'Lamp turn front bulb L': (AMBER * (1., 1.5, 4.), 1.), 'Lamp repeater L': (AMBER, 1.)},
  'head': {'Lamp position front': (np.array([1., 0, 0]), .95), 'Lamp position front bulb': (np.array([1., 0, 0]), 1.),
           'Lamp low beam': (np.array([0, 1., 0]), 1.), 'Lamp high beam': (np.array([.0, 0, 1.]), 1.), 'Lamp high beam bulb': (np.array([0, 0, 1.]), 1.)},
}
OTHER_SIDE = {'left': 'right', 'turnLeft': 'turnRight'}


class Large:
  """The large model: x ahead, y left, z up from the ground under its middle; which material each triangle is of, and what that is when lit."""

  def __init__(self, path):
    scene = trimesh.load(path, force='scene')
    self.names, self.lit, v, n, uv, f, m, wheel = [], {}, [], [], [], [], [], []
    count = 0
    for node in scene.graph.nodes_geometry:
      place, name = scene.graph[node]
      mesh, material = scene.geometry[name], scene.geometry[name].visual.material
      if material.name not in self.names:
        self.names.append(material.name)
        if getattr(material, 'emissiveTexture', None) is not None:
          self.lit[material.name] = np.asarray(material.emissiveTexture.convert('RGB')).astype(np.float32) / 255.
      turn = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]], float)                # the file has it facing -x, y up
      v.append((mesh.vertices @ place[:3, :3].T + place[:3, 3]) @ turn.T)
      n.append(mesh.vertex_normals @ place[:3, :3].T @ turn.T)
      places = getattr(mesh.visual, 'uv', None)
      uv.append(places if places is not None else np.zeros((len(mesh.vertices), 2)))
      f.append(mesh.faces + count)
      m.append(np.full(len(mesh.faces), self.names.index(material.name)))
      up = scene.graph.transforms.parents
      above = [node]
      while above[-1] in up:
        above.append(up[above[-1]])
      wheel.append(np.full(len(mesh.faces), any(str(one).startswith('Wheel ') for one in above)))
      count += len(mesh.vertices)
    self.v, self.n, self.uv, self.f, self.m, self.wheel = (np.concatenate(a) for a in (v, n, uv, f, m, wheel))
    self.n /= np.maximum(np.linalg.norm(self.n, axis=1), 1e-9)[:, None]
    body = self.v[self.f[~self.wheel]].reshape(-1, 3)
    self.v[:, 0] -= (body[:, 0].min() + body[:, 0].max()) / 2
    self.v[:, 2] -= self.v[self.f[self.wheel]][..., 2].min()

  def of(self, *names):
    """Which triangles are of one of these."""
    return np.isin(self.m, [i for i, name in enumerate(self.names) if name in names])


def hull(car):
  """How far places are from the outside of the car, below 0 in it, on a grid from its lowest corner on. Its joints and its grille are closed."""
  used = car.f[~car.wheel & ~car.of(*NOT_ITS_SHAPE) & (car.v[car.f][..., 1].max(1) > -.1)]
  a, b, c = car.v[used[:, 0]], car.v[used[:, 1]], car.v[used[:, 2]]
  area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
  rng = np.random.default_rng(1)
  which = np.repeat(np.arange(len(used)), np.ceil(area / .004**2 * 1.6).astype(int))
  r, s = np.sqrt(rng.random(len(which))), rng.random(len(which))
  share = np.stack([1 - r, r * (1 - s), r * s], 1)
  spots, facing = (np.einsum('ij,ijk->ik', share, t[used[which]]) for t in (car.v, car.n))
  low = np.array([BOX[0][0] - CELL * 6, -CELL * 6, -CELL * 6])                    # both halves are alike: a little of the other one will do
  dims = np.ceil((np.array([BOX[1][0], BOX[1][1], BOX[1][2]]) + CELL * 6 - low) / CELL).astype(int)
  full = np.zeros(dims, bool)
  at = np.round((spots - low) / CELL).astype(int)
  ok = ((at >= 0) & (at < dims)).all(1)
  full[tuple(at[ok].T)] = True
  # it is open below: a floor inside of its bumpers and sills, and the inner walls of its wheel houses
  x, y, z = (low[k] + CELL * np.arange(dims[k]) for k in range(3))
  plan = ndimage.binary_closing(np.pad(full[..., (z > .15) & (z < .50)].any(2), 12), iterations=8)[12:-12, 12:-12]
  plan = ndimage.binary_fill_holes(np.concatenate([plan[:, ::-1], plan], 1))[:, dims[1]:]
  beside = np.abs(x[:, None] - np.array(car.hubs)).min(1)
  full[..., np.argmin(np.abs(z - .24))] |= ndimage.binary_erosion(plan, iterations=2, border_value=1) & ~((beside < .36)[:, None] & (y > .56))
  full[:, np.argmin(np.abs(y - .56))] |= (np.hypot(beside[:, None], z - .316) < .37) & (z > .23)
  far = ndimage.distance_transform_edt(~full) * CELL
  # what has something of it above, below, beside, before and behind it is in it, though there may be a hole somewhere
  inner = np.logical_or.accumulate(full, 0) & np.logical_or.accumulate(full[::-1], 0)[::-1] & np.logical_or.accumulate(full[:, ::-1], 1)[:, ::-1]
  inner &= np.logical_or.accumulate(full, 2) & np.logical_or.accumulate(full[..., ::-1], 2)[..., ::-1]
  inner = ndimage.binary_closing(np.concatenate([inner[:, 6:0:-1], inner[:, 0:]], 1), iterations=3)[:, 6:]
  open_, _ = ndimage.label((far > GAP) & ~inner)
  outside = open_ == open_[0, -1, -1]
  d = ndimage.distance_transform_edt(~outside) * CELL - GAP
  d = np.where(outside, far, -d)                                                # below 0 in it
  # near it the triangles themselves say it better
  near = np.argwhere(np.abs(d) < 2.2 * CELL)
  p = low + CELL * near
  _, q = cKDTree(spots).query(p, workers=-1)
  away = p - spots[q]
  g = np.stack([ndimage.map_coordinates(part, near.T, order=1) for part in np.gradient(ndimage.gaussian_filter(d, 1.2))], 1)
  g /= np.maximum(np.linalg.norm(g, axis=1), 1e-9)[:, None]
  cosine = np.einsum('ij,ij->i', facing[q], g)
  flat = np.einsum('ij,ij->i', away, facing[q] * np.sign(cosine)[:, None])
  good = (np.abs(cosine) > .6) & (np.linalg.norm(away, axis=1) < 2.2 * CELL) & (np.abs(flat - d[tuple(near.T)]) < 1.3 * CELL)
  d[tuple(near[good].T)] = flat[good]
  return ndimage.gaussian_filter(d.astype(np.float32), ROUND), low


def function(d, low):
  held = ndimage.spline_filter(d, 3, output=np.float32)

  def shape(p):
    q = ((np.stack([p[:, 0], np.abs(p[:, 1]), p[:, 2]], 1) - low) / CELL).T
    return ndimage.map_coordinates(held, q, order=3, mode='nearest', prefilter=False)
  return shape


# --- rays -----------------------------------------------------------------------------------------------------------------------
TREES = {}


def tree(car, which):
  used, index = np.unique(car.f[which], return_inverse=True)
  return BVHTree.FromPolygons(car.v[used].tolist(), index.reshape(-1, 3).tolist(), all_triangles=True), np.flatnonzero(which)


def cast(job):
  name, start, way, most = job
  (bvh, _), hit, far = TREES[name], np.full(len(start), -1), np.full(len(start), np.inf)
  ray = bvh.ray_cast
  for i, (a, b) in enumerate(zip(start.tolist(), way.tolist(), strict=True)):
    _, _, index, distance = ray(a, b, most)
    if index is not None:
      hit[i], far[i] = index, distance
  return hit, far


def close(job):
  name, spots, most = job
  (bvh, _), hit, far = TREES[name], np.full(len(spots), -1), np.zeros(len(spots))
  for i, p in enumerate(spots.tolist()):
    _, _, index, distance = bvh.find_nearest(p, most)
    if index is not None:
      hit[i], far[i] = index, distance
  return hit, far


def nearest(pool, name, spots, most):
  """The triangle of that tree that is next to each place (-1: none so near) and how far it is."""
  got = list(pool.map(close, [(name, a, most) for a in np.array_split(spots, len(spots) // 20000 + 1)]))
  hit, far = (np.concatenate(a) for a in zip(*got, strict=True))
  return np.where(hit >= 0, TREES[name][1][hit], -1), far


def rays(pool, name, start, way, most):
  """The first triangle of that tree in the way (-1: none) and how far it is."""
  parts = max(1, len(start) // 40000)
  got = list(pool.map(cast, [(name, a, b, most) for a, b in zip(np.array_split(start, parts), np.array_split(way, parts), strict=True)]))
  hit, far = (np.concatenate(a) for a in zip(*got, strict=True))
  return np.where(hit >= 0, TREES[name][1][hit], -1), far


def at_hit(car, hit, place):
  """Its smooth normal and its place in its picture, where a triangle was hit."""
  t = car.f[hit]
  a, b, c = (car.v[t[:, k]] for k in range(3))
  whole = np.cross(b - a, c - a)
  size = np.maximum((whole * whole).sum(1), 1e-18)
  share = np.stack([(np.cross(c - b, place - b) * whole).sum(1), (np.cross(a - c, place - c) * whole).sum(1)], 1) / size[:, None]
  share = np.clip(np.column_stack([share, 1 - share.sum(1)]), 0, 1)
  n = np.einsum('ij,ijk->ik', share, car.n[t])
  return n / np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None], np.einsum('ij,ijk->ik', share, car.uv[t])


def seen(car, pool, p, n):
  """What one sees at places p of the surface facing n: (hit, how far, start, way, what covers it, 0..1 of it that is red glass)."""
  way = -n.copy()
  for view, end in ((BEHIND, p[:, 0] < 0), (BEFORE, p[:, 0] > 0)):
    much = np.clip(-(n @ view), 0, 1) * end
    way += 1.5 * (much * soft(much, .12, .4))[:, None] * view
  way /= np.linalg.norm(way, axis=1)[:, None]
  start = p - way * .05
  hit, far = rays(pool, 'solid', start, way, .32)
  # the smooth surface goes around an edge a little beside it: a ray that goes past it there shall see the paint next to it. Joints stay,
  # and what is black in its face
  astray = np.flatnonzero((hit < 0) | (far > .062) & (p[:, 0] < 1.7) & (car.m[hit] != car.names.index('Gap dark')))
  if len(astray):
    near, away = nearest(pool, 'solid', p[astray], .012)
    paint = (near >= 0) & (car.m[near] == car.names.index('Paint polar white'))
    hit[astray[paint]], far[astray[paint]] = near[paint], .05 + away[paint]
  cover, over = rays(pool, 'clear', start, way, .32)
  cover = np.where(over < far, cover, -1)
  return hit, far, start, way, cover


def lookup(picture, uv):
  h, w = picture.shape[:2]
  return picture[np.clip((1 - uv[:, 1]) * h, 0, h - 1).astype(int), np.clip(uv[:, 0] * w, 0, w - 1).astype(int)]


def colours(car, hit, far, start, way, cover, sky):
  """Of what is seen there: red, green, blue (0..1) and how it shines."""
  out, shine = np.full((len(hit), 3), .055), np.full(len(hit), .05)
  on = hit >= 0
  n, uv = np.zeros((len(hit), 3)), np.zeros((len(hit), 2))
  n[on], uv[on] = at_hit(car, hit[on], (start + way * np.where(on, far, 0)[:, None])[on])
  n = np.where((np.einsum('ij,ij->i', n, way) > 0)[:, None], -n, n)
  kind = np.where(on, car.m[hit], -1)
  up = np.interp(n[:, 2], [-1., -.35, -.05, .12, .45, 1.], [.34, .46, .60, .90, 1.02, 1.10])
  for i, name in enumerate(car.names):
    mine = kind == i
    if not mine.any():
      continue
    base = name[:-2] if name.endswith((' L', ' R')) else name
    if name == 'Paint polar white':
      out[mine] = white(n[mine], sky[mine])
    elif base in METAL:
      out[mine] = METAL[base] / 255. * up[mine, None] * np.array([.985, 1., 1.03]) * (.55 + .45 * sky[mine, None])
    else:
      out[mine] = np.array(PLAIN.get(base, (30, 31, 35))) / 255. * (.80 + .30 * soft(n[mine, 2:], -.2, .8)) * (.6 + .4 * sky[mine, None])
    if name in car.lit and base != 'Lamp low beam':                             # what its picture shows of its shape
      out[mine] *= .62 + .75 * lookup(car.lit[name], uv[mine]).max(1, keepdims=True)
    shine[mine] = SHINE.get(name, .12)
  for name, much in SEEN_THROUGH.items():
    mine = (cover >= 0) & (car.m[cover] == car.names.index(name))
    if name == 'Lens red':
      out[mine] = out[mine] * np.array([.90, .30, .32]) + np.array([.040, .006, .011])
      shine[mine] = .3
    else:
      out[mine] = out[mine] * (1 - much) + much * .75
      shine[mine] = .3
  return np.clip(out, 0, 1), shine


def light(car, pool, hit, far, start, way, lamp, sides):
  """What that lamp adds there. sides: +1 for the left lamp, -1 the right one, 0 for both."""
  out = np.zeros((len(hit), 3))
  if lamp == 'brake':                             # it is behind the rear window
    hit, far = rays(pool, 'stop', start, way, .5)
  on = np.flatnonzero(hit >= 0)
  place = start[on] + way[on] * far[on, None]
  on, place = (a[(place[:, 1] * sides > 0) | (sides == 0)] for a in (on, place))
  _, uv = at_hit(car, hit[on], place)
  for name, (colour, much) in LAMPS[lamp].items():
    for one in {name, name.replace(' L', ' R') if name.endswith(' L') and sides <= 0 else name}:
      if one not in car.names:
        raise SystemExit(f'the model has no {one}')
      mine = car.m[hit[on]] == car.names.index(one)
      level = lookup(car.lit[one], uv[mine]).max(1, keepdims=True) if one in car.lit else 1.
      out[on[mine]] = np.clip(level * 1.25, 0, 1) * colour * much
  return out


def several(p, n, size, times=4):
  """Places around each p on the surface, for a picture without teeth: times x places."""
  a = np.cross(n, np.where(np.abs(n[:, 2:]) < .8, [[0., 0, 1]], [[1., 0, 0]]))
  a /= np.linalg.norm(a, axis=1)[:, None]
  b = np.cross(n, a)
  for u, v in np.array([(-.25, -.10), (.10, -.25), (.25, .10), (-.10, .25)])[:times] * size:
    yield p + u * a + v * b


def wheel_face(car, pool, hub, radius):
  """Its front left wheel from the left, WHEEL_PX wide."""
  k = (np.arange(WHEEL_PX * 3) + .5) / (WHEEL_PX * 3) * 2 - 1
  x, z = (a.ravel() for a in np.meshgrid(k, -k))
  start = np.stack([hub[0] - x * radius, np.full(len(x), hub[1] + .06), hub[2] + z * radius], 1)
  way = np.tile([0., -1., 0.], (len(x), 1))
  hit, far = rays(pool, 'wheels', start, way, .3)
  sky = np.clip(1. - (far - .055) / .11, .25, 1.)
  c, _ = colours(car, hit, far, start, way, np.full(len(x), -1), sky)
  c[np.hypot(x, z) > 1.] = .12
  return c.reshape(WHEEL_PX, 3, WHEEL_PX, 3, 3).mean((1, 3))


def lamp_parts(car, pool, shape, v, n, f):
  """The lamps' light on the triangles where it is, each with its own place in the glow picture."""
  steps = np.array([(a, b, 10 - a - b) for a in range(11) for b in range(11 - a)]) / 10
  middle = v[f].mean(1)
  lamps = np.flatnonzero(np.isin(car.m, [i for i, name in enumerate(car.names) if any(name in part for part in LAMPS.values()) or name.endswith(' R')]))
  near = np.flatnonzero(cKDTree(car.v[car.f[lamps]].mean(1)).query(middle)[0] < .16)
  p = np.einsum('kc,tcd->tkd', steps, v[f[near]]).reshape(-1, 3)
  m = np.einsum('kc,tcd->tkd', steps, n[f[near]]).reshape(-1, 3)
  look = seen(car, pool, p, m / np.linalg.norm(m, axis=1)[:, None])
  todo = [(name, name, 1 if name in OTHER_SIDE else 0) for name in LAMPS] + [(OTHER_SIDE[name], name, -1) for name in OTHER_SIDE]
  way, number, _ = ego_shape.pieces(v, f, n)
  boxes = []                                      # (lamp, its triangles, where their corners are, metres)
  for name, like, side in todo:
    lit = light(car, pool, *look[:4], like, side).max(1).reshape(len(near), -1).max(1) > .03
    for i in np.unique(number[near[lit]]):
      mine = near[lit][number[near[lit]] == i]
      boxes.append((name, like, side, mine, ego_shape.flat(v[f[mine]].reshape(-1, 3), way[mine[0]]).reshape(-1, 3, 2)))
  low, high = (np.array([edge(q, axis=(0, 1)) for *_, q in boxes]) for edge in (np.min, np.max))
  a, b, pad = 100., 1500., 6
  while b - a > 2.:
    k = (a + b) / 2
    at = ego_shape.placed(np.ceil((high - low) * k).astype(int) + 2 * pad + 1, GLOW)
    a, b = (k, b) if at is not None else (a, k)
  at = ego_shape.placed(np.ceil((high - low) * a).astype(int) + 2 * pad + 1, GLOW)
  picture, known = np.zeros((GLOW, GLOW, 3)), np.zeros((GLOW, GLOW), bool)
  parts = {}
  for (name, like, side, mine, q), l, spot in zip(boxes, low, at, strict=True):
    used, index = np.unique(f[mine], return_inverse=True)
    index, place = index.reshape(-1, 3), np.zeros((len(used), 2))
    place[index.reshape(-1)] = ((q - l) * a).reshape(-1, 2) + spot + pad + .5
    y, x, p, _ = ego_shape.texels(v, place, index, used, GLOW)
    p, facing, _ = ego_shape.shaded(shape, p)
    c = np.mean([light(car, pool, *seen(car, pool, one, facing)[:4], like, side) for one in several(p, facing, 1 / a)], 0)
    box = slice(spot[1], int(y.max()) + 1), slice(spot[0], int(x.max()) + 1)
    picture[y, x], known[y, x] = c, True
    lens = known[box]                             # its lens is lit a little beside the brightest, too
    wide = np.stack([ndimage.gaussian_filter(picture[box][..., i], .010 * a) for i in range(3)], -1)
    picture[box] = np.where(lens[..., None], np.maximum(picture[box], (0. if name == 'head' else .30) * wide), 0.)
    first = len(parts.setdefault(name, {'v': [], 'f': [], 'uv': []})['v'])
    parts[name]['v'] += used.tolist()
    parts[name]['f'] += (index + first).tolist()
    parts[name]['uv'] += (place / GLOW).tolist()
  around(picture, known, 5)
  print(f'glow {a:.0f} px/m')
  out = []
  for name in ('left', 'right', 'brake', 'tail', 'reverse', 'head', 'turnLeft', 'turnRight'):
    part = parts[name]
    at = np.array(part['v'])
    out.append({'name': name, 'lamp': name, 'v': v[at], 'n': n[at], 'uv': np.array(part['uv']), 'shine': np.zeros(len(at)), 'f': np.array(part['f'])})
  return out, picture


def main(path):
  car = Large(path)
  tyre = [car.v[car.f[car.wheel & car.of('Tyre') & (car.v[car.f][:, 0, 0] * end > 0) & (car.v[car.f][:, 0, 1] > 0)]].reshape(-1, 3) for end in (1, -1)]
  car.hubs = tuple((t[:, 0].min() + t[:, 0].max()) / 2 for t in tyre)
  radius, hub_z = np.ptp(tyre[0][:, 0]) / 2, (tyre[0][:, 2].min() + tyre[0][:, 2].max()) / 2
  wheel_y, width = tyre[0][:, 1].max() - .006, np.ptp(tyre[0][:, 1]) - .01
  body = car.v[car.f[~car.wheel & ~car.of('Mirror lower black', 'Mirror glass', 'Lamp repeater L', 'Lamp repeater R')]].reshape(-1, 3)
  print('hubs', car.hubs, 'radius', radius, 'wheels', wheel_y, width, 'length', np.ptp(body[:, 0]))
  shape = function(*hull(car))
  v, f = ego_shape.surface(shape, BOX, .0125)
  many = len(f)
  v, f = ego_shape.fewer(v, f, .0012)
  v[:, 1] = np.where(v[:, 1] < .003, 0., v[:, 1])
  v, f = ego_shape.whole(v, f)
  n = ego_shape.gradient(shape, v)
  n /= np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None]
  print(f'{2 * many} -> {len(f)} triangles')
  middle, facing = v[f].mean(1), n[f].mean(1)
  hub = np.min([np.hypot(middle[:, 0] - x, middle[:, 2] - hub_z) for x in car.hubs], 0)
  bare = (hub < radius + .10) & (np.abs(middle[:, 1]) < wheel_y - .10) | (facing[:, 2] < -.75) & (middle[:, 2] < .40)
  shown = f[~bare]

  clear = car.of(*SEEN_THROUGH)
  TREES.update(solid=tree(car, ~car.wheel & ~clear), clear=tree(car, ~car.wheel & clear), stop=tree(car, car.of('Lamp high mount brake')),
               wheels=tree(car, car.wheel & (car.v[car.f][:, 0, 1] > 0)))
  with ProcessPoolExecutor(7, mp_context=get_context('fork')) as pool:
    face, tread = wheel_face(car, pool, (car.hubs[0], wheel_y, hub_z), radius), tread_picture(WHEEL_PX, TREAD_PX)
    w, tall = WHEEL_PX + 8, WHEEL_PX + 6 + TREAD_PX + 8
    corners, spots, tris, (bx, by) = ego_shape.atlas(v, shown, n, SIZE, np.array([1.25, 1.55, .95, .95, .85, .5]), (w + w // 2 + 4, tall))
    y, x, p, _ = ego_shape.texels(v, spots, tris, corners, SIZE)
    p, facing, sky = ego_shape.shaded(shape, p)
    sheet, there = np.zeros((SIZE, SIZE)), np.zeros((SIZE, SIZE))                # without the steps of the grid, on white paint one sees them
    sheet[y, x], there[y, x] = sky, 1.
    sky = (ndimage.gaussian_filter(sheet, 7.) / np.maximum(ndimage.gaussian_filter(there, 7.), 1e-6))[y, x]
    got = [colours(car, *seen(car, pool, one, facing), sky) for one in several(p, facing, .0042)]
    colour, shine = np.mean([c for c, _ in got], 0), np.mean([s for _, s in got], 0)
    lamps, glow = lamp_parts(car, pool, shape, v, n, shown)
  house = np.min([np.hypot(p[:, 0] - one, p[:, 2] - hub_z) for one in car.hubs], 0)
  dark = np.maximum((house < radius + .035) & (np.abs(p[:, 1]) < wheel_y - .035), (facing[:, 2] < -.6) & (p[:, 2] < .30))
  colour[dark], shine[dark] = .035, 0.
  skin, known, shining = np.zeros((SIZE, SIZE, 3)), np.zeros((SIZE, SIZE), bool), np.zeros((SIZE, SIZE))
  skin[y, x], known[y, x], shining[y, x] = colour, True, shine
  places, quick = wheels_in(skin, known, (bx, by), face, tread)
  around(skin, known, 6)
  black = np.array([bx + w + 6, by + tall // 2 + 12])
  skin[black[1] - 4:black[1] + 5, black[0] - 4:black[0] + 5] = .035
  picture, lamp = OUT / 'ego_elantra_skin.jpg', OUT / 'ego_elantra_glow.png'
  Image.fromarray(np.uint8(np.round(np.clip(skin, 0, 1) * 255))).save(picture, quality=91, subsampling=0, optimize=True)
  Image.fromarray(np.uint8(np.round(np.clip(glow, 0, 1) * 255))).save(lamp, optimize=True)
  at = np.clip(spots.astype(int), 0, SIZE - 1)
  rest, index = np.unique(f[bare], return_inverse=True)
  parts = [{'name': 'body', 'v': np.concatenate([v[corners], v[rest]]), 'n': np.concatenate([n[corners], n[rest]]),
            'uv': np.concatenate([spots, np.tile(black + .5, (len(rest), 1))]) / SIZE,
            'shine': np.concatenate([shining[at[:, 1], at[:, 0]], np.zeros(len(rest))]),
            'f': np.concatenate([tris, index.reshape(-1, 3) + len(corners)])}, *lamps]
  parts += wheel_parts(car.hubs, wheel_y, hub_z, radius, .205, width, places)
  sizes = {'length': round(float(np.ptp(body[:, 0])), 3), 'width': 1.8, 'height': 1.44}
  listed = write(OUT / 'ego_elantra_mesh.bin', {**sizes, 'skin': picture.name, 'glow': lamp.name, 'quick': quick, 'stamp': stamp(picture, lamp)}, parts)
  print(sizes, {q['name']: q['triangles'] for q in listed}, *((q.name, q.stat().st_size) for q in sorted(OUT.glob('ego_elantra_[msg]*'))))


if __name__ == '__main__':
  main(Path(sys.argv[1]))
