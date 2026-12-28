#!/usr/bin/env python3
"""The user's 2023 Traverse Redline as a light 3D model for the FFSD views, from the detailed one that was made for it
(Traverse-Redline-2023.glb and .blend, 1,420,902 triangles, not in the repository). Its surfaces came out uneven, so gen_ego_traverse.py
makes the Traverse now, into the same files: this is kept for how it was done.

  python3 openpilot/selfdrive/carrot/web/tools/gen_ego_mesh.py <folder with both files> <python that has bpy 4.3>
(needs numpy, cv2 and clang++; two minutes)

Hundreds of small parts would flicker at the size of a screen's car. So gen_ego_mesh.cc puts one closed shell around the
detailed car, gen_ego_bake.py (in Blender) bakes how it looks under an even sky onto that shell, and this packs the two:

ego_traverse_mesh.bin: 'HLM1', the length of the header (uint32), the header (JSON: unit, length, width, height, skin, glow,
parts) and the data that the header points into. A part has a lamp (None: the whole car) and pos (int16 x4, times unit), nrm
(int8 x4 / 127), uv (uint16 x2 / 65535, from the pictures' top left), shine (uint8 / 255) and idx (uint16 x3 per triangle).
x ahead, y left, z up, metres, from the ground under the middle of the car.
ego_traverse_skin.jpg: its colours, light and shade included. ego_traverse_glow.png: what its lamps add; the parts 'left',
'right', 'brake' and 'head' are the triangles where they are.
"""
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / 'assets/pretty'
GAP, TOLERANCE = .035, .002                       # m: narrower gaps are closed; how far the shell may be off
SIZE, UNIT, EXPOSURE = 2048, .0001, .87
LEFT_OUT = re.compile(r'Infinity|cove|floor$|wiper|demister|Panel split|Handle hinge|badge|formed roof rail|Rail • flush gasket', re.I)
RAIL = 'Traverse • formed roof rail'


def matrix(node):
  if 'matrix' in node:
    return np.array(node['matrix']).reshape(4, 4).T
  x, y, z, w = node.get('rotation', [0, 0, 0, 1])
  turn = np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)], [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                   [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])
  out = np.eye(4)
  out[:3, :3], out[:3, 3] = turn * np.array(node.get('scale', [1, 1, 1])), node.get('translation', [0, 0, 0])
  return out


def normals(v, f):
  return np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])


def read_glb(path):
  """Every object as (name, corners, triangles)."""
  raw = Path(path).read_bytes()
  size = int(np.frombuffer(raw, '<u4', 1, 12)[0])
  scene, data = json.loads(raw[20:20 + size]), raw[20 + size + 8:]
  kinds, widths = {5126: '<f4', 5125: '<u4', 5123: '<u2', 5121: 'u1'}, {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}

  def values(index):
    a = scene['accessors'][index]
    view, width = scene['bufferViews'][a['bufferView']], widths[a['type']]
    return np.frombuffer(data, kinds[a['componentType']], a['count'] * width, view.get('byteOffset', 0) + a.get('byteOffset', 0)).reshape(-1, width)

  found = []

  def walk(index, parent):
    node = scene['nodes'][index]
    m = parent @ matrix(node)
    for part in scene['meshes'][node['mesh']]['primitives'] if 'mesh' in node else ():
      v = (m[:3, :3] @ values(part['attributes']['POSITION']).T).T + m[:3, 3]
      f = values(part['indices']).reshape(-1, 3).astype(np.int32)
      if np.linalg.det(m[:3, :3]) < 0:
        f = f[:, ::-1]
      found.append((re.sub(r'\.\d+$', '', node.get('name', '')), np.stack([-v[:, 0], v[:, 2], v[:, 1]], 1), f))
    for child in node.get('children', ()):
      walk(child, m)
  for root in scene['scenes'][0]['nodes']:
    walk(root, np.eye(4))
  return found


def rails(objects):
  """Each roof rail every 2 cm along the car: x, the y of its middle, half its width and the z of its top."""
  for name, v, _ in objects:
    if name == RAIL:
      x = np.arange(v[:, 0].min() + .005, v[:, 0].max(), .02)
      cut = [v[abs(v[:, 0] - a) < .025] for a in x]
      low, high, top = (np.array([pick(c[:, k]) for c in cut]) for pick, k in ((np.min, 1), (np.max, 1), (np.max, 2)))
      smooth = [np.convolve(np.pad(a, 2, 'edge'), np.ones(5) / 5, 'valid') for a in ((low + high) / 2, (high - low) / 2, top)]
      yield np.column_stack([x, *smooth])


def solid(rail):
  """It stands on arches a few cm above the roof, too fine for the shell: a bar down into the roof instead."""
  side = np.array([(-1, 0, 1.6), (-1, -.018, 0), (-.72, -.005, 0), (0, 0, 0), (.72, -.005, 0), (1, -.018, 0), (1, 0, 1.6)])
  v = np.concatenate([[(x, y + a * half, z or top + down) for a, down, z in side] for x, y, half, top in rail])
  n, k = len(side), len(rail)
  quads = [(i * n + a, i * n + (a + 1) % n, i * n + n + (a + 1) % n, i * n + n + a) for i in range(k - 1) for a in range(n)]
  f = [t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))]
  f += [t for a in range(1, n - 1) for t in ((0, a + 1, a), ((k - 1) * n, (k - 1) * n + a, (k - 1) * n + a + 1))]
  f = np.array(f)
  return v, f if np.einsum('ij,ij->', v[f[:, 0]] - v.mean(0), normals(v, f)) > 0 else f[:, ::-1]


def shell(objects, folder):
  """corners and triangles"""
  keep = [o[1:] for o in objects if not LEFT_OUT.search(o[0])] + [solid(rail) for rail in rails(objects)]
  corners, sizes = [v for v, _ in keep], np.cumsum([0] + [len(v) for v, _ in keep])
  triangles = [f + k for (_, f), k in zip(keep, sizes, strict=False)]
  corners.append(np.array([[-2.2, -.8, .24], [2.2, -.8, .24], [2.2, .8, .24], [-2.2, .8, .24]]))       # closed below
  triangles.append(np.array([[0, 1, 2], [0, 2, 3]]) + sizes[-1])
  v, f = np.concatenate(corners).astype('<f4'), np.concatenate(triangles).astype('<i4')
  (folder / 'in.bin').write_bytes(np.array([len(v), len(f)], '<i4').tobytes() + v.tobytes() + f.tobytes())
  build = ['clang++', '-std=c++17', '-O3', '-ffast-math', '-pthread', str(HERE / 'gen_ego_mesh.cc'), '-o', str(folder / 'shell')]
  if sys.platform == 'darwin':
    sdk = subprocess.check_output(['xcrun', '--show-sdk-path'], text=True).strip()
    build[1:1] = ['-isysroot', sdk, f'-I{sdk}/usr/include/c++/v1']
  subprocess.run(build, check=True)
  subprocess.run([folder / 'shell', folder / 'in.bin', folder / 'shell.bin', str(GAP), str(TOLERANCE)], check=True)
  raw = (folder / 'shell.bin').read_bytes()
  nv, nt = np.frombuffer(raw, '<i4', 2)
  return np.frombuffer(raw, '<f4', nv * 3, 8).reshape(-1, 3), np.frombuffer(raw, '<i4', nt * 3, 8 + nv * 12).reshape(-1, 3)


def srgb(x):
  x = np.clip(x, 0, 1)
  return np.where(x <= .0031308, 12.92 * x, 1.055 * x ** (1 / 2.4) - .055)


def sized(a, size=SIZE):
  k = a.shape[0] // size
  return a.reshape(size, k, size, k, -1).mean((1, 3)) if k > 1 else a


def paint(uv, values, size=SIZE):
  """each triangle in one value"""
  out, q = np.zeros((size, size), np.float32), np.stack([uv[..., 0] * size, (1 - uv[..., 1]) * size], -1)
  for t, value in zip(q, values, strict=True):
    if value:
      cv2.fillConvexPoly(out, np.round(t * 16).astype(np.int32), float(value), shift=4)
  return out


def filled(a, sure):
  """where nothing was hit: from what lies around it"""
  steps = [(a * sure, sure)]
  while steps[-1][0].shape[0] > 4:
    c, w = (v.reshape(v.shape[0] // 2, 2, v.shape[1] // 2, 2, -1).sum((1, 3)) for v in steps[-1])
    steps.append((c / np.maximum(w, 1e-9) * np.minimum(w, 1.), np.minimum(w, 1.)))
  out = steps[-1][0] / np.maximum(steps[-1][1], 1e-9)
  for c, w in steps[-2::-1]:
    out = c + (1 - np.minimum(w, 1.)) * np.repeat(np.repeat(out, 2, 0), 2, 1)
  return out


def on_rails(corners, uv, size, along):
  """The pixels on a rail and beside it: rows, columns, how far from it (below 0: on it) and how far below its top."""
  found = [np.zeros((4, 0))]
  for rail in along:
    x, y, z = np.moveaxis(corners, -1, 0)
    near = (abs(y - np.interp(x, rail[:, 0], rail[:, 1])).min(1) < .12) & (z.max(1) > 1.6) & (x.max(1) > rail[0, 0] - .04) & (x.min(1) < rail[-1, 0] + .04)
    for corner, place in zip(corners[near], np.stack([uv[near][..., 0], 1 - uv[near][..., 1]], -1) * size - .5, strict=True):
      (x0, y0), (x1, y1) = np.floor(place.min(0)).astype(int) - 1, np.ceil(place.max(0)).astype(int) + 2
      column, row = (a.ravel() for a in np.meshgrid(np.arange(max(x0, 0), min(x1, size)), np.arange(max(y0, 0), min(y1, size))))
      share = np.linalg.pinv(np.vstack([place.T, np.ones(3)])) @ np.stack([column, row, np.ones(len(row))])
      inside = (share > -1.5 / max(1., np.ptp(place, 0).min())).all(0)      # and the pixels at its rim
      (px, py, pz), row, column = share[:, inside].T.dot(corner).T, row[inside], column[inside]
      middle, half, top = (np.interp(px, rail[:, 0], rail[:, k]) for k in (1, 2, 3))
      off = np.maximum(abs(py - middle) - half, np.maximum(rail[0, 0] - px, px - rail[-1, 0]))
      found.append(np.stack([row, column, off - .006, top - pz]))
  return np.concatenate(found, 1)


def pictures(v, f, uv, along, baked):
  """the skin, the glow (both sRGB, 0 to 1), how strong a lamp is and where there is glass"""
  light, hit = baked['lit'], (baked['hit'][..., :1] > .5).astype(np.float32)
  middle = v[f].mean(1)
  light = filled(light, hit)
  row, column, off, below = on_rails(v[f], uv, len(light), along)      # not those of the detailed car: painted, with their shade
  at, on, beside = (row.astype(int), column.astype(int)), off < 0, (off > .03) & (off < .06)
  roof, shade = np.median(light[at][beside], 0), .7 + .3 * np.clip(off / .03, 0, 1)[:, None] ** .7
  color = np.where(on[:, None], (.008 + .014 * np.clip((.03 - below) / .025, 0, 1))[:, None], roof * shade)
  use = off < .03
  light[at[0][use], at[1][use]] = color[use]
  skin = srgb(sized(light) * EXPOSURE).astype(np.float32)
  skin = np.clip(cv2.bilateralFilter(skin, 5, .035, 1.6), 0, 1)                  # the grain of the baking
  dark = np.clip((.30 - cv2.GaussianBlur(skin.max(2), (0, 0), 1.5)) / .08, 0, 1)      # a lamp is behind black glass
  lamp = cv2.morphologyEx(sized(baked['lamp']), cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (41, 41)))
  front = paint(uv, np.where(middle[:, 0] > 1.9, middle[:, 2], 0))      # and nothing of what lies beside it in the picture alone
  rear, ahead = paint(uv, (middle[:, 0] < -1.7) & (middle[:, 2] > .8)), front > 0
  red, white = lamp[..., 0] * dark * rear, np.where(front > .86, lamp[..., 1] * dark * .45, sized(baked['mask'])[..., 1] * ahead)
  red, white = (np.clip(1.1 * a + .55 * cv2.GaussianBlur(a, (0, 0), 4.4) + .25 * cv2.GaussianBlur(a, (0, 0), 10), 0, 1) * there
                for a, there in ((red.astype(np.float32), rear), (white.astype(np.float32), ahead)))
  return skin, np.clip(red[..., None] * [1., .10, .08] + white[..., None] * [1., .97, .9], 0, 1), np.maximum(red, white), sized(baked['mask'])[..., 2]


def pack(v, f, uv, along, baked):
  skin, glow, strong, glass = pictures(v, f, uv, along, baked)
  cv2.imwrite(str(OUT / 'ego_traverse_skin.jpg'), np.round(skin * 255).astype(np.uint8)[..., ::-1],
              [cv2.IMWRITE_JPEG_QUALITY, 88, cv2.IMWRITE_JPEG_SAMPLING_FACTOR, cv2.IMWRITE_JPEG_SAMPLING_FACTOR_444])
  cv2.imwrite(str(OUT / 'ego_traverse_glow.png'), np.round(glow * 255).astype(np.uint8)[..., ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 9])

  def at(picture, places):                        # places: 0 to 1 from the top left
    q = np.clip((places * SIZE).astype(int), 0, SIZE - 1)
    return picture[q[..., 1], q[..., 0]]

  uv = uv * (1, -1) + (0, 1)
  steps = np.array([(a, b, 8 - a - b) for a in range(9) for b in range(9 - a)]) / 8
  lit = at(strong, np.einsum('kc,tcd->tkd', steps, uv)).max(1) > .03
  x, y, z = v[f].mean(1).T
  tail = lit & (x < -1.7) & (z < 1.4)
  lamps = {None: np.ones(len(f), bool), 'left': tail & (y > 0), 'right': tail & (y < 0), 'brake': lit & (x < -1.7) & (z > 1.4), 'head': lit & (x > 1.5)}
  # a corner has a place of its own in each piece of the picture
  corners, index = np.unique(np.column_stack([f.ravel(), np.round(uv.reshape(-1, 2) * 65535).astype(int)]), axis=0, return_inverse=True)
  of, uv, index = corners[:, 0], corners[:, 1:], index.reshape(-1, 3)
  n, across = np.zeros_like(v), normals(v, f)
  for k in range(3):
    np.add.at(n, f[:, k], across)
  n = (n / np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None])[of]
  shine = np.where(at(cv2.GaussianBlur(glass, (0, 0), 1.5), uv / 65535) > .5, .95, np.where(at(skin.mean(2), uv / 65535) > .45, .42, .12))
  assert len(of) < 65536 and all(part.any() for part in lamps.values())
  data, listed = bytearray(), []

  def put(values):
    data.extend(bytes(-len(data) % 4))
    data.extend(values.tobytes())
    return len(data) - values.nbytes

  for lamp, mine in lamps.items():
    use, idx = np.unique(index[mine], return_inverse=True)
    none = np.zeros((len(use), 1))
    listed.append({'name': lamp or 'body', 'lamp': lamp, 'vertices': len(use), 'triangles': int(mine.sum()),
                   'pos': put(np.round(np.hstack([v[of[use]] / UNIT, none])).astype('<i2')),
                   'nrm': put(np.round(np.hstack([n[use] * 127, none])).astype(np.int8)),
                   'uv': put(uv[use].astype('<u2')), 'shine': put(np.round(shine[use] * 255).astype(np.uint8)), 'idx': put(idx.astype('<u2'))})
  head = json.dumps({'unit': UNIT, 'length': 5.23, 'width': 2., 'height': 1.8, 'skin': 'ego_traverse_skin.jpg', 'glow': 'ego_traverse_glow.png',
                     'parts': listed}, separators=(',', ':')).encode()
  head += b' ' * (-len(head) % 4)
  (OUT / 'ego_traverse_mesh.bin').write_bytes(b'HLM1' + np.array([len(head)], '<u4').tobytes() + head + bytes(data))
  print({p['name']: p['triangles'] for p in listed}, *((p.name, p.stat().st_size) for p in OUT.glob('ego_traverse_[msg]*')))


def main():
  model, blender = Path(sys.argv[1]).resolve(), sys.argv[2]
  with tempfile.TemporaryDirectory() as folder:
    folder = Path(folder)
    objects = read_glb(model / 'Traverse-Redline-2023.glb')
    v, f = shell(objects, folder)
    subprocess.run([blender, HERE / 'gen_ego_bake.py', model / 'Traverse-Redline-2023.blend', folder], check=True, stdout=subprocess.DEVNULL)
    baked = {k: np.load(folder / f'{k}.npy')[..., :3] for k in ('lit', 'mask', 'hit', 'lamp')}
    pack(v, f, np.load(folder / 'uv.npy').astype(float), list(rails(objects)), baked)


if __name__ == '__main__':
  main()
