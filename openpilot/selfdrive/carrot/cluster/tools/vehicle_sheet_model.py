"""Road users for HUD layout 2 built from three-view sheets (offline tool, for gen_layout2_vehicle_sprites.py).

vehicle_sheets/*.webp are generated three-view sheets (2026-12-12, image generation, transparent background): each row
is one road user seen from directly above (front up), from directly behind and from its right side (front right),
orthographic, the behind and side views at one scale. A model is the shape all three outlines agree on (each outline
pushed along its view's axis and the three intersected, edges softened a little), painted from the view that faces
each point (the side view, mirrored, on the left side too) and lit by the sprite generator like the old ones. Red
paint in the views is the lamp mask.

Sizes: each model's height is set (HEIGHT_M) and its width and length follow from the behind and side views; the
top view is stretched to that width and length (it is drawn at its own scale). The pedestrian's top view does not
match the other two (arms forward), so only its behind and side outlines are used.
"""
import os

import numpy as np
from PIL import Image
from scipy import ndimage as ndi

SHEETS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vehicle_sheets")
# kind: (sheet, row, height in metres, top view used, anchor: "rear" (rear centre on the ground) or "centre")
SHEETS = {
  "car": ("car_truck.webp", 0, 1.45, True, "rear"),
  "truck": ("car_truck.webp", 1, 2.80, True, "rear"),
  "moto": ("moto_ped.webp", 0, 1.70, True, "rear"),
  "ped": ("moto_ped.webp", 1, 1.75, False, "centre"),
}
ROW_SPLIT_Y = 750
COLUMNS = {"top": (0, 600), "rear": (600, 1150), "side": (1150, 2000)}
PAD = 24            # px of empty border around each outline, so its distance field reaches past it
EDGE_SOFT_M = 0.02  # the three outlines meet with this much rounding
LAMP_REDNESS = 0.10
SDF_BLUR_PX = 2.5
SEEN_TOL_M = 0.12


class View:
  """One orthographic view: its outline as a signed distance (metres) and its paint, over a pixel grid that maps to
  two model axes: col = (a - a0) / da, row = (b0 - b) / db (b points up the picture)."""

  def __init__(self, rgba, a0, da, b0, db):
    self.a0, self.da, self.b0, self.db = a0, da, b0, db
    alpha = rgba[..., 3].astype(float) / 255.0
    inside = ndi.gaussian_filter(alpha, 1.0) > 0.5
    s = float(np.sqrt(da * db))
    # smoothed: a distance field straight off the pixel grid makes slanted faces (a rear window seen from the side) a
    # staircase whose steps flip between facing up and facing back, which striped the paint
    self.sdf = ndi.gaussian_filter(ndi.distance_transform_edt(~inside) - ndi.distance_transform_edt(inside), SDF_BLUR_PX) * s
    rgb = rgba[..., :3].astype(float) / 255.0
    self.lum = rgb @ np.array([0.299, 0.587, 0.114])
    self.red = np.clip(rgb[..., 0] - 0.5 * (rgb[..., 1] + rgb[..., 2]), 0.0, 1.0)
    self.inside = inside.astype(float)
    self.h, self.w = inside.shape

  def _cell(self, a, b):
    return (a - self.a0) / self.da, (self.b0 - b) / self.db

  def _bilinear(self, grid, col, row):
    c = np.clip(col, 0.0, self.w - 1.001)
    r = np.clip(row, 0.0, self.h - 1.001)
    c0, r0 = np.floor(c).astype(int), np.floor(r).astype(int)
    fc, fr = c - c0, r - r0
    top = grid[r0, c0] * (1 - fc) + grid[r0, c0 + 1] * fc
    bot = grid[r0 + 1, c0] * (1 - fc) + grid[r0 + 1, c0 + 1] * fc
    return top * (1 - fr) + bot * fr

  def distance(self, a, b):
    col, row = self._cell(a, b)
    d = self._bilinear(self.sdf, col, row)
    out_c = np.maximum(np.maximum(-col, col - (self.w - 1)), 0.0) * self.da
    out_r = np.maximum(np.maximum(-row, row - (self.h - 1)), 0.0) * self.db
    return d + np.sqrt(out_c * out_c + out_r * out_r)

  def paint(self, a, b):
    col, row = self._cell(a, b)
    return (self._bilinear(self.lum, col, row), self._bilinear(self.red, col, row),
            self._bilinear(self.inside, col, row))


def _crop(sheet, row, column):
  rgba = np.asarray(Image.open(os.path.join(SHEETS_DIR, sheet)).convert("RGBA"))
  y0, y1 = (0, ROW_SPLIT_Y) if row == 0 else (ROW_SPLIT_Y, rgba.shape[0])
  x0, x1 = COLUMNS[column]
  part = rgba[y0:y1, x0:x1].copy()
  solid = part[..., 3] > 128
  lab, n = ndi.label(ndi.binary_dilation(solid, iterations=3))
  sizes = ndi.sum(solid, lab, range(1, n + 1))
  keep = np.isin(lab, [i + 1 for i, s in enumerate(sizes) if s >= 0.02 * sizes.max()])
  part[~keep] = 0  # stray marks the generator left around a view
  ys, xs = np.nonzero(part[..., 3] > 128)
  return part[ys.min():ys.max() + 1, xs.min():xs.max() + 1]


# The generated car's tail lamps are slanted wedges that read as angry eyes (user, 2026-12-12): they are painted out
# and the car gets two slim level lamps at the same height instead (height and inner end as a fraction of the
# behind view's height and width; the outer end follows the body's edge). Its side and top views lose their lamp
# paint too, so the lamps are on the rear face only.
REPAINT_LAMPS = {"car": {"centre": 0.42, "height": 0.05, "inner": 0.31}}
LAMP_OFF = np.array([89.0, 46.0, 45.0])  # the views' own unlit lamp red
# The pedestrian is one colour, its shirt's (user, 2026-12-12): trousers, head and hands are painted the shirt's grey,
# keeping only the fine shading (folds, the outline of an arm) so it does not go flat. The shirt is read from the
# behind view at this fraction of the height from the top.
ONE_COLOUR = {"ped": (0.28, 0.45)}
ONE_COLOUR_DETAIL = 0.5


def _lum(im):
  return im[..., :3].astype(float) @ np.array([0.299, 0.587, 0.114])


def _one_colour(views, rows):
  """Repaint every view the colour the behind view (views[0]) has between rows (fractions from the top), keeping the
  views' fine shading."""
  rear = views[0]
  h = rear.shape[0]
  band = rear[int(rows[0] * h):int(rows[1] * h)]
  shirt = float(np.median(_lum(band)[band[..., 3] > 128]))
  out = []
  for im in views:
    lum = _lum(im)
    solid = (im[..., 3] > 128).astype(float)
    local = ndi.gaussian_filter(lum * solid, 4.0) / np.maximum(ndi.gaussian_filter(solid, 4.0), 1e-6)
    grey = np.clip(shirt + ONE_COLOUR_DETAIL * (lum - local), 0, 255)
    new = im.copy()
    new[..., :3] = grey[..., None].astype(np.uint8)
    out.append(new)
  return out


def _red_mask(rgba):
  rgb = rgba[..., :3].astype(float) / 255.0
  return (np.clip(rgb[..., 0] - 0.5 * (rgb[..., 1] + rgb[..., 2]), 0.0, 1.0) > LAMP_REDNESS) & (rgba[..., 3] > 128)


def _paint_out(rgba, mask):
  """Fill the masked pixels with the paint above and below them (per column, blended across the hole), so the body's
  own shading carries on through where a lamp was."""
  out = rgba.astype(float)
  hole = ndi.binary_dilation(mask, iterations=3) & (rgba[..., 3] > 128)
  for c in np.nonzero(hole.any(0))[0]:
    rows = np.nonzero(hole[:, c])[0]
    runs = np.split(rows, np.nonzero(np.diff(rows) > 1)[0] + 1)
    for run in runs:
      above, below = run[0] - 1, run[-1] + 1
      ok_a = above >= 0 and rgba[above, c, 3] > 128
      ok_b = below < rgba.shape[0] and rgba[below, c, 3] > 128
      if not (ok_a or ok_b):
        continue
      top = out[above, c, :3] if ok_a else out[below, c, :3]
      bot = out[below, c, :3] if ok_b else top
      t = (run - above) / float(below - above)
      out[run, c, :3] = top * (1 - t[:, None]) + bot * t[:, None]
  # and soften what is left of the old lamp's outline
  soft = ndi.gaussian_filter(out[..., :3], (1.5, 1.5, 0))
  ring = ndi.binary_dilation(hole, iterations=2)
  out[..., :3] = np.where(ring[..., None], soft, out[..., :3])
  return out


def _level_lamps(rgba, centre, height, inner):
  h, w = rgba.shape[:2]
  out = _paint_out(rgba, _red_mask(rgba))
  yc, r = centre * h, max(1.5, height * h / 2.0)
  row = rgba[int(round(yc)), :, 3] > 128
  cols = np.nonzero(row)[0]
  left_edge, right_edge = cols.min() + 2.0, cols.max() - 2.0
  ys, xs = np.mgrid[0:h, 0:w].astype(float)
  alpha = np.zeros((h, w))
  for x0, x1 in ((left_edge + r, inner * w - r), (w - inner * w + r, right_edge - r)):
    px = np.clip(xs, x0, x1)
    d = np.sqrt((xs - px) ** 2 + (ys - yc) ** 2) - r
    alpha = np.maximum(alpha, np.clip(0.5 - d, 0.0, 1.0))
  alpha *= rgba[..., 3] > 128
  # a lens: a little lighter along its top, darker along its bottom
  t = np.clip((ys - (yc - r)) / (2 * r), 0.0, 1.0)[..., None]
  lens = LAMP_OFF * (1.25 - 0.45 * t)
  out[..., :3] = out[..., :3] * (1 - alpha[..., None]) + lens * alpha[..., None]
  return np.clip(out, 0, 255).astype(np.uint8)


def _smax(a, b, k):
  h = np.clip(0.5 - 0.5 * (b - a) / k, 0, 1)
  return b * (1 - h) + a * h + k * h * (1 - h)


class SheetModel:
  """parts(px, py, pz) and mat(...) for navdy_vehicle_render.render, with the model's length squashed by kz (the
  scene's distance compression): model z = squashed z / kz. Model axes: x right, y up, z ahead of the vehicle."""

  def __init__(self, kind, kz=1.0):
    sheet, row, height, use_top, anchor = SHEETS[kind]
    self.kz = kz
    rear, side = _crop(sheet, row, "rear"), _crop(sheet, row, "side")
    repaint = REPAINT_LAMPS.get(kind)
    if repaint:
      rear = _level_lamps(rear, **repaint)
      side = np.clip(_paint_out(side, _red_mask(side)), 0, 255).astype(np.uint8)
    top_view = _crop(sheet, row, "top") if use_top else None
    if kind in ONE_COLOUR:
      rear, side, *rest = _one_colour([rear, side] + ([top_view] if use_top else []), ONE_COLOUR[kind])
      top_view = rest[0] if rest else None
    ppm = rear.shape[0] / height  # the behind and side views share a scale
    self.width, self.height, self.length = rear.shape[1] / ppm, height, side.shape[1] / ppm
    self.z_rear = -self.length / 2.0
    self.anchor_z = self.z_rear if anchor == "rear" else 0.0
    def pad(im):
      return np.pad(im, ((PAD, PAD), (PAD, PAD), (0, 0)))

    m = PAD / ppm
    self.rear = View(pad(rear), -self.width / 2.0 - m, 1.0 / ppm, height + m, 1.0 / ppm)
    self.side = View(pad(side), self.z_rear - m, 1.0 / ppm, height + m, 1.0 / ppm)
    self.top = None
    if use_top:
      top = top_view
      if repaint:
        top = np.clip(_paint_out(top, _red_mask(top)), 0, 255).astype(np.uint8)
      da, db = self.width / top.shape[1], self.length / top.shape[0]
      self.top = View(pad(top), -self.width / 2.0 - PAD * da, da, self.z_rear + self.length + PAD * db, db)
    body = self.rear.lum[self.rear.inside > 0.5]
    self.paint_lum = float(np.percentile(body, 80))  # the body colour: the lighter part of the behind view
    # where each view sees the model's surface first (true model, not squashed): a point is painted from a view only
    # if that view sees it, so e.g. the top view's slightly misplaced rear window is not laid over the rear window the
    # behind view shows (the generated views do not line up to the centimetre)
    self.rear_first = self._first_hit(self.rear, lambda a, b, t: (a, b, self.z_rear - 0.2 + t))
    self.side_first = self._first_hit(self.side, lambda a, b, t: (self.width / 2.0 + 0.2 - t, b, a))
    self.top_first = None if self.top is None else self._first_hit(self.top, lambda a, b, t: (a, self.height + 0.2 - t, b))

  def _hull(self, x, y, z):
    d = _smax(self.rear.distance(x, y), self.side.distance(z, y), EDGE_SOFT_M)
    if self.top is not None:
      d = _smax(d, self.top.distance(x, z), EDGE_SOFT_M)
    return d

  def _first_hit(self, view, point):
    """How far into the model each pixel of a view sees before it meets the surface (metres from its start plane;
    large where it sees nothing)."""
    rows, cols = np.mgrid[0:view.h, 0:view.w]
    a = view.a0 + cols.ravel() * view.da
    b = view.b0 - rows.ravel() * view.db
    t = np.zeros(a.shape)
    for _ in range(160):
      d = self._hull(*point(a, b, t))
      t += np.where(d > 1e-4, np.maximum(d, 1e-4) * 0.9, 0.0)
    return np.where(t < 8.0, t, 99.0).reshape(view.h, view.w)

  def parts(self, px, py, pz):
    d = self._hull(px, py, pz / self.kz) * self.kz  # a lower bound on the squashed model's distance: safe to march
    return {"hull": d}, d

  def _seen(self, view, first, a, b, depth):
    col, row = view._cell(a, b)
    return (np.abs(depth - view._bilinear(first, col, row)) < SEEN_TOL_M).astype(float)

  def mat(self, name, x, y, z, nx, ny, nz):
    z = z / self.kz
    nz = nz * self.kz  # back to the true model's normal (the squash steepens it)
    n = np.sqrt(nx * nx + ny * ny + nz * nz) + 1e-12
    nx, ny, nz = nx / n, ny / n, nz / n
    # The scene looks at a road user from behind and a little above, so what the behind view sees is painted from it;
    # the side view paints the sides, the top view what only it sees (the roof, the bonnet, the boot lid).
    seen_rear = self._seen(self.rear, self.rear_first, x, y, z - (self.z_rear - 0.2))
    seen_side = self._seen(self.side, self.side_first, z, y, self.width / 2.0 + 0.2 - np.abs(x))
    views = [(self.rear, x, y, seen_rear * (0.3 + np.maximum(-nz, 0.0))),
             (self.side, z, y, seen_side * np.abs(nx) ** 2)]
    if self.top is not None:
      seen_top = self._seen(self.top, self.top_first, x, z, self.height + 0.2 - y)
      views.append((self.top, x, z, seen_top * np.maximum(ny, 0.0) ** 2 * (1.0 - seen_rear)))
    lum = np.zeros(x.shape)
    total = np.zeros(x.shape)
    for view, a, b, facing in views:
      v_lum, _, v_in = view.paint(a, b)
      w = facing * v_in + 1e-6 * v_in
      lum += w * v_lum
      total += w
    lum = np.where(total > 0, lum / np.maximum(total, 1e-12), self.paint_lum)
    # the lamps are the red the behind view shows, where it sees the point (lit by the scene when the car brakes);
    # unlit they keep the view's own dark red as grey
    lamp = (self.rear.paint(x, y)[1] > LAMP_REDNESS) & (seen_rear > 0.5)
    alb = np.clip(lum / self.paint_lum, 0.0, 1.25) * 0.80
    glass = (lum < 0.45 * self.paint_lum) & ~lamp
    return alb, np.zeros(x.shape), glass, lamp
