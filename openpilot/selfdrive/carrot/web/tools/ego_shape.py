"""A car as one smooth surface: where a function of the place is 0, it is below 0 inside. Its parts are cut and joined with round edges,
so that nothing is dented, and the light on it is worked out from the function and not from the triangles. x ahead, y left, z up, metres,
from the ground under the middle of the car. (needs numpy, scipy and clang++)"""
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.interpolate import PchipInterpolator

HERE = Path(__file__).resolve().parent


def curve(points, soft=.03, step=.002):
  """A smooth line through about these (at, value), at in ascending order; it goes on as it ends."""
  at, value = np.array(points, float).T
  x = np.arange(at[0] - 1., at[-1] + 1., step)
  slope = PchipInterpolator(at, value)
  inner = np.clip(x, at[0], at[-1])
  y = slope(inner) + np.where(x < at[0], (x - at[0]) * slope(at[0], 1), 0.) + np.where(x > at[-1], (x - at[-1]) * slope(at[-1], 1), 0.)
  y = ndimage.gaussian_filter1d(y, soft / step, mode='nearest')
  return lambda v: np.interp(v, x, y)


def both(a, b, r):
  """Inside of both, the edge between them round."""
  return np.minimum(np.maximum(a, b), -r) + np.hypot(np.maximum(a + r, 0.), np.maximum(b + r, 0.))


def either(a, b, r):
  return -both(-a, -b, r)


def ball(p, at, size, r):
  """A box around `at`, its edges round."""
  q = np.abs(p - at) - np.array(size) + r
  return np.linalg.norm(np.maximum(q, 0.), axis=1) + np.minimum(q.max(1), 0.) - r


def inside_of(points, q):
  """How far places q in a picture are from the edge of a shape, below 0 in it."""
  a = np.array(points, float)
  b = np.roll(a, -1, 0)
  far, cross = np.full(len(q), np.inf), np.zeros(len(q), int)
  for (ax, ay), (bx, by) in zip(a, b, strict=True):
    dx, dy = bx - ax, by - ay
    t = np.clip(((q[:, 0] - ax) * dx + (q[:, 1] - ay) * dy) / max(dx * dx + dy * dy, 1e-9), 0., 1.)
    far = np.minimum(far, np.hypot(q[:, 0] - ax - t * dx, q[:, 1] - ay - t * dy))
    if ay != by:
      cross += ((ay > q[:, 1]) != (by > q[:, 1])) & (q[:, 0] < ax + (q[:, 1] - ay) * dx / dy)
  return np.where(cross % 2 == 1, -far, far)


def arch(x, z, hubs, up, sizes, bend=2.7):
  """How far beyond the edge of the wheel houses, below 0 in them. sizes: how far ahead, behind and above the hub each goes"""
  far = []
  for hub, (ahead, behind, above) in zip(hubs, sizes, strict=True):
    dx, a = np.abs(x - hub), np.where(x > hub, ahead, behind)
    far.append((((dx / a)**bend + (np.maximum(z - up, 0.) / above)**bend)**(1 / bend) - 1.) * a)
  return np.minimum(*far)


def fin(x, y, z, back, top):
  """The aerial on its roof."""
  high = .062 * (1. - np.clip((x - back - .015) / .17, 0., 1.))**.8
  far = np.hypot(np.maximum(y - .004 - .012 * np.clip((top + .055 - z) / .06, 0., 1.), 0.), np.maximum(np.abs(z - top + .03) - .012 - high, 0.)) - .008
  return np.maximum(far, np.maximum(back - x, x - back - .185))


def step(x, a, b):
  t = np.clip((x - a) / (b - a), 0., 1.)
  return t * t * (3. - 2. * t)


def gradient(shape, p, e=.002):
  return np.stack([(shape(p + d) - shape(p - d)) / (2 * e) for d in np.eye(3) * e], 1)


def onto(shape, p, turns=4, most=.02):
  """The places on the surface next to p."""
  for _ in range(turns):
    g = gradient(shape, p)
    p = p - g * np.clip(shape(p) / np.maximum((g * g).sum(1), .05), -most, most)[:, None]
  return p


def surface(shape, box, h):
  """Its left half (y >= 0) as corners and triangles, about h apart: surface nets."""
  (x0, _, z0), (x1, y1, z1) = box
  axes = [np.arange(x0, x1 + h, h), np.arange(-2, int(y1 / h) + 2) * h, np.arange(z0, z1 + h, h)]      # two layers beyond the middle
  d = np.empty(tuple(len(a) for a in axes), np.float32)
  b = 8
  for i in range(0, d.shape[0], b):               # what lies far from it is only inside or outside
    j, k = np.meshgrid(np.arange(0, d.shape[1], b), np.arange(0, d.shape[2], b), indexing='ij')
    middle = np.stack([np.full(j.size, axes[0][i] + b * h / 2), axes[1][j.ravel()] + b * h / 2, axes[2][k.ravel()] + b * h / 2], 1)
    far = shape(middle)
    for (q, r), m in zip(np.stack([j.ravel(), k.ravel()], 1), far, strict=True):
      part = slice(i, i + b), slice(q, q + b), slice(r, r + b)
      if abs(m) > 1.6 * b * h:
        d[part] = m
      else:
        g = np.meshgrid(*(a[c] for a, c in zip(axes, part, strict=True)), indexing='ij')
        d[part] = shape(np.stack([a.ravel() for a in g], 1)).reshape(g[0].shape)
  inside = d < 0
  cells = np.zeros(tuple(n - 1 for n in d.shape), int)
  for i in range(8):
    cells += inside[tuple(slice(i >> k & 1, d.shape[k] - 1 + (i >> k & 1)) for k in range(3))]
  at = np.argwhere((cells > 0) & (cells < 8))
  name = np.full(cells.shape, -1)
  name[tuple(at.T)] = np.arange(len(at))
  total, count = np.zeros((len(at), 3)), np.zeros(len(at))
  for i in range(8):
    for k in range(3):
      if i >> k & 1:
        continue
      a, b = at + [i >> j & 1 for j in range(3)], at + [(i | 1 << k) >> j & 1 for j in range(3)]
      da, db = d[tuple(a.T)], d[tuple(b.T)]
      cut = (da < 0) != (db < 0)
      place = a[cut].astype(float)
      place[:, k] += da[cut] / (da[cut] - db[cut])
      total[cut] += place
      count[cut] += 1
  v = np.stack([axes[k][0] + total[:, k] / count * h for k in range(3)], 1)
  f = []
  for k in range(3):
    i, j = (k + 1) % 3, (k + 2) % 3
    lo = np.argwhere(np.diff(inside.astype(np.int8), axis=k) != 0)
    lo = lo[(lo[:, i] > 0) & (lo[:, j] > 0) & (lo[:, i] < d.shape[i] - 1) & (lo[:, j] < d.shape[j] - 1)]
    e = np.eye(3, dtype=int)
    q = np.stack([name[tuple((lo - m).T)] for m in (0 * e[i], e[i], e[i] + e[j], e[j])], 1)
    out = inside[tuple(lo.T)]
    q = np.where(out[:, None], q, q[:, ::-1])
    f += [q[:, [0, 1, 2]], q[:, [0, 2, 3]]]
  f = np.concatenate(f)
  v = onto(shape, v)
  # nothing beyond the middle, and what is there lies on it
  f = f[v[f][..., 1].min(1) > -.25 * h]
  v[:, 1] = np.where(v[:, 1] < .75 * h, 0., v[:, 1])
  return tidy(v, f)


def tidy(v, f):
  used, index = np.unique(f, return_inverse=True)
  return v[used], index.reshape(-1, 3)


def fewer(v, f, off):
  """As few triangles as do, nowhere more than about `off` from it. Open edges stay."""
  with tempfile.TemporaryDirectory() as folder:
    tool, a, b = (Path(folder) / n for n in ('tool', 'in', 'out'))
    build = ['clang++', '-std=c++17', '-O3', str(HERE / 'gen_ego_fewer.cc'), '-o', str(tool)]
    if sys.platform == 'darwin':
      sdk = subprocess.check_output(['xcrun', '--show-sdk-path'], text=True).strip()
      build[1:1] = ['-isysroot', sdk, f'-I{sdk}/usr/include/c++/v1']
    subprocess.run(build, check=True)
    a.write_bytes(np.array([len(v), len(f)], '<i4').tobytes() + v.astype('<f4').tobytes() + f.astype('<i4').tobytes())
    subprocess.run([tool, a, b, str(off)], check=True)
    raw = b.read_bytes()
  n, m = np.frombuffer(raw, '<i4', 2)
  return tidy(np.frombuffer(raw, '<f4', 3 * n, 8).reshape(-1, 3).astype(float), np.frombuffer(raw, '<i4', 3 * m, 8 + 12 * n).reshape(-1, 3).astype(int))


def whole(v, f):
  """Both halves."""
  other = np.where(v[:, 1] == 0., np.arange(len(v)), len(v) + np.arange(len(v)))
  return tidy(np.concatenate([v, v * (1, -1, 1)]), np.concatenate([f, other[f[:, ::-1]]]))


# --- the picture on it ---------------------------------------------------------------------------------------------------------
WAYS = np.array([(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)], float)      # from where each piece is seen


def pieces(v, f, n):
  """What each triangle is seen from, and the number of the piece it is in: triangles beside each other, seen from the same side."""
  across = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
  area = np.linalg.norm(across, axis=1) / 2
  facing = n[f].mean(1) @ WAYS.T * (1.12, 1.12, 1., 1., 1., .9)
  way = facing.argmax(1)
  edge = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), 1)
  _, name = np.unique(edge, axis=0, return_inverse=True)
  order = np.argsort(name.ravel(), kind='stable')
  same = name.ravel()[order]
  pair = np.flatnonzero(same[1:] == same[:-1])
  a, b = order[pair] % len(f), order[pair + 1] % len(f)
  for _ in range(6):                              # edges without teeth
    votes = np.zeros((len(f), 6))
    np.add.at(votes, (a, way[b]), 1.)
    np.add.at(votes, (b, way[a]), 1.)
    way = np.where(facing > .45, facing + .10 * votes, -1.).argmax(1)

  def joined(way):
    number = np.arange(len(f))
    keep = way[a] == way[b]
    while True:
      low = np.minimum(number[a[keep]], number[b[keep]])
      new = number.copy()
      np.minimum.at(new, a[keep], low)
      np.minimum.at(new, b[keep], low)
      new = new[new]
      if (new == number).all():
        return np.unique(number, return_inverse=True)[1]
      number = new

  for _ in range(4):                              # small ones go with what is around them
    number = joined(way)
    size = np.bincount(number, area)
    small = size[number] < .004
    for one, other in ((a, b), (b, a)):
      go = small[one] & ~small[other] & (facing[one, way[other]] > .2)
      way[one[go]] = way[other[go]]
  return way, joined(way), area


def flat(v, way):
  """Where a piece's corners are, as one sees them from its side: right and up, metres."""
  x, y, z = v.T
  return np.stack([(y, -y, -x, x, y, y)[way], (z, z, z, z, x, -x)[way]], 1)


def placed(sizes, side):
  """The upper left corner of each box (w, h) in a square of `side`, or None if they do not fit: from the largest on, as high as they can."""
  sky = np.zeros(side, int)
  out = np.zeros((len(sizes), 2), int)
  for i in np.argsort(-sizes.max(1), kind='stable'):
    w, h = sizes[i]
    if w > side:
      return None
    top = np.lib.stride_tricks.sliding_window_view(sky, w).max(1)
    x = int(top.argmin())
    if top[x] + h > side:
      return None
    out[i] = x, top[x]
    sky[x:x + w] = top[x] + h
  return out


def atlas(v, f, n, size, finer, room, pad=10):
  """Unfolds it onto a picture of size x size. finer: how much larger each way is drawn (WAYS), room: a box (w, h) that is left free.
  Returns corners (index into v), where each is in the picture (px), triangles, and the corner of the free box."""
  way, number, _ = pieces(v, f, n)
  parts = []
  for i in range(number.max() + 1):
    mine = np.flatnonzero(number == i)
    parts.append((mine, flat(v[f[mine]].reshape(-1, 3), way[mine[0]]).reshape(-1, 3, 2) * finer[way[mine[0]]]))
  low, high = np.array([q.min((0, 1)) for _, q in parts]), np.array([q.max((0, 1)) for _, q in parts])
  a, b, at = 50., 900., None
  while b - a > 1.:
    k = (a + b) / 2
    sizes = np.concatenate([np.ceil((high - low) * k).astype(int) + 2 * pad + 1, [room]])
    now = placed(sizes, size)
    a, b, at = (k, b, now) if now is not None else (a, k, at)
  corners, spots, tris = [], [], np.zeros_like(f)
  count = 0
  for (mine, q), l, spot in zip(parts, low, at, strict=False):
    used, index = np.unique(f[mine], return_inverse=True)
    place = np.zeros((len(used), 2))
    place[index.reshape(-1)] = ((q - l) * (a, a)).reshape(-1, 2) + spot + pad + .5
    corners.append(used)
    spots.append(place)
    tris[mine] = index.reshape(-1, 3) + count
    count += len(used)
  print(f'{len(parts)} pieces, {a:.0f} px/m')
  return np.concatenate(corners), np.concatenate(spots), tris, tuple(at[-1])


def texels(v, spots, f, corners, size):
  """Every pixel that a triangle covers: row, column, its place on the car and the triangle."""
  rows, columns, where, which = [], [], [], []
  for i, t in enumerate(f):
    q = spots[t] - .5
    (x0, y0), (x1, y1) = np.floor(q.min(0)).astype(int), np.ceil(q.max(0)).astype(int) + 1
    x, y = (a.ravel() for a in np.meshgrid(np.arange(x0, x1), np.arange(y0, y1)))
    (ax, ay), (bx, by), (cx, cy) = q
    area = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
    if abs(area) < 1e-6:
      continue
    s = ((x - ax) * (cy - ay) - (cx - ax) * (y - ay)) / area
    t2 = ((bx - ax) * (y - ay) - (x - ax) * (by - ay)) / area
    share = np.stack([1. - s - t2, s, t2])
    slack = .75 * max(np.linalg.norm(q[1] - q[0]), np.linalg.norm(q[2] - q[1]), np.linalg.norm(q[0] - q[2])) / abs(area)
    on = (share > -slack).all(0) & (x >= 0) & (y >= 0) & (x < size) & (y < size)
    rows.append(y[on])
    columns.append(x[on])
    where.append(share[:, on].T @ v[corners[t]])
    which.append(np.full(on.sum(), i))
  y, x, p, i = (np.concatenate(a) for a in (rows, columns, where, which))
  _, first = np.unique(y * size + x, return_index=True)
  return y[first], x[first], p[first], i[first]


def shaded(shape, p, workers=5):
  """The places on the surface itself, the way it faces there, and how much of the sky it sees past the rest of the car (0..1)."""
  def one(p):
    p = onto(shape, p, 2, .008)
    n = gradient(shape, p, .0025)
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None]
    hidden = np.zeros(len(p))
    for far, much in ((.02, .30), (.05, .27), (.11, .22), (.22, .16), (.40, .10)):
      hidden += much * np.clip(1. - shape(p + n * far) / far, 0., 1.)
    return p, n, np.clip(1. - 1.1 * hidden, 0., 1.)
  with ThreadPoolExecutor(workers) as pool:
    out = list(pool.map(one, np.array_split(p, max(1, len(p) // 40000))))
  return tuple(np.concatenate(a) for a in zip(*out, strict=True))
