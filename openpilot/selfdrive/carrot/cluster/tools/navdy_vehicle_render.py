# ruff: noqa  -- kept line-for-line identical to the Navdy tool it was copied from (offline use only)
"""Navdy HUD vehicle renderer (SDF ray marcher), copied from the Navdy v180 sprite tooling
(~/Documents/navdy/hud_patches/v180-vehicle-sprites/tools/render.py, our own code) so HUD layout 2 can render the same
car at its own viewing angles. Only gen_layout2_vehicle_sprites.py uses it; nothing imports it at runtime."""
import math, sys
import numpy as np
from PIL import Image

def L(x, y, z): return np.sqrt(x*x + y*y + z*z)

def rbox(px, py, pz, bx, by, bz, r):
  qx, qy, qz = np.abs(px)-bx+r, np.abs(py)-by+r, np.abs(pz)-bz+r
  return L(np.maximum(qx, 0), np.maximum(qy, 0), np.maximum(qz, 0)) + np.minimum(np.maximum(qx, np.maximum(qy, qz)), 0) - r

def cylx(px, py, pz, r, h):
  dx, dy = np.sqrt(py*py+pz*pz)-r, np.abs(px)-h
  return np.minimum(np.maximum(dx, dy), 0) + np.sqrt(np.maximum(dx, 0)**2 + np.maximum(dy, 0)**2)

def caps(px, py, pz, a, b, r):
  pax, pay, paz = px-a[0], py-a[1], pz-a[2]
  bax, bay, baz = b[0]-a[0], b[1]-a[1], b[2]-a[2]
  h = np.clip((pax*bax+pay*bay+paz*baz)/(bax*bax+bay*bay+baz*baz), 0, 1)
  return L(pax-bax*h, pay-bay*h, paz-baz*h) - r

def sph(px, py, pz, c, r): return L(px-c[0], py-c[1], pz-c[2]) - r

def smin(a, b, k):
  h = np.clip(0.5+0.5*(b-a)/k, 0, 1)
  return b*(1-h) + a*h - k*h*(1-h)

# ---------------- models: parts(px,py,pz) -> dict name->dist ; scene = min over groups
def car_parts(px, py, pz):
  body = rbox(px, py-0.62, pz, 0.93, 0.32, 2.30, 0.17)
  t = np.clip((py-0.92)/0.55, 0, 1)
  f = 1 - 0.24*t
  cab = rbox(px/f, py-1.17, pz-0.10-0.42*t, 0.82, 0.26, 1.18, 0.15)*f
  shell = smin(body, cab, 0.07)
  w = np.minimum.reduce([cylx(px-sx, py-0.36, pz-sz, 0.36, 0.12) for sx in (-0.82, 0.82) for sz in (-1.45, 1.45)])
  return {'body': body, 'cab': cab, 'shell': shell, 'wheel': w}, np.minimum(shell, w)

def truck_parts(px, py, pz):
  box = rbox(px, py-1.90, pz+0.20, 1.22, 1.40, 2.70, 0.07)
  cab = rbox(px, py-1.35, pz-3.35, 1.15, 0.95, 0.85, 0.22)
  bump = rbox(px, py-0.52, pz+2.92, 1.10, 0.07, 0.05, 0.03)
  w = np.minimum.reduce([cylx(px-sx, py-0.50, pz+1.8, 0.50, 0.27) for sx in (-0.93, 0.93)] +
                        [cylx(px-sx, py-0.50, pz-3.25, 0.50, 0.15) for sx in (-1.0, 1.0)])
  return {'box': box, 'cab': cab, 'bump': bump, 'wheel': w}, np.minimum.reduce([box, cab, bump, w])

def moto_parts(px, py, pz):
  tr = cylx(px, py-0.31, pz+0.66, 0.31, 0.095)
  tf = cylx(px, py-0.31, pz-0.76, 0.31, 0.065)
  body = rbox(px, py-0.72, pz-0.05, 0.17, 0.15, 0.62, 0.10)
  tail = rbox(px, py-0.86, pz+0.60, 0.11, 0.05, 0.08, 0.04)
  torso = caps(px, py, pz, (0, 1.00, -0.18), (0, 1.43, 0.02), 0.19)
  helm = sph(px, py, pz, (0, 1.64, 0.08), 0.15)
  legs = np.minimum(caps(px, py, pz, (-0.15, 0.98, -0.12), (-0.21, 0.70, 0.22), 0.075),
                    caps(px, py, pz, (0.15, 0.98, -0.12), (0.21, 0.70, 0.22), 0.075))
  arms = np.minimum(caps(px, py, pz, (-0.20, 1.36, -0.02), (-0.27, 1.10, 0.42), 0.06),
                    caps(px, py, pz, (0.20, 1.36, -0.02), (0.27, 1.10, 0.42), 0.06))
  d = {'tire': np.minimum(tr, tf), 'body': body, 'tail': tail, 'torso': torso, 'helm': helm, 'legs': legs, 'arms': arms}
  return d, np.minimum.reduce(list(d.values()))

def ped_parts(px, py, pz):
  legs = np.minimum(caps(px, py, pz, (-0.10, 0.08, 0), (-0.10, 0.84, 0), 0.075),
                    caps(px, py, pz, (0.10, 0.08, 0), (0.10, 0.84, 0), 0.075))
  torso = rbox(px, py-1.16, pz, 0.19, 0.30, 0.11, 0.09)
  head = sph(px, py, pz, (0, 1.63, 0), 0.115)
  arms = np.minimum(caps(px, py, pz, (-0.25, 1.38, 0), (-0.28, 0.92, 0.02), 0.055),
                    caps(px, py, pz, (0.25, 1.38, 0), (0.28, 0.92, 0.02), 0.055))
  d = {'legs': legs, 'torso': torso, 'head': head, 'arms': arms}
  return d, np.minimum.reduce(list(d.values()))

PAINT = 0.80
def car_mat(name, x, y, z, nx, ny, nz):
  alb = np.full(x.shape, PAINT); emi = np.zeros(x.shape); glass = np.zeros(x.shape, bool); lamp = np.zeros(x.shape, bool)
  isw = name == 'wheel'; alb[isw] = 0.10
  cab = name == 'cab'
  t = np.clip((y-0.92)/0.55, 0, 1)
  g_rear = cab & (nz < -0.40) & (np.abs(x) < 0.70*(1-0.24*t)) & (y > 0.99) & (y < 1.38)
  g_side = cab & (np.abs(nx) > 0.55) & (y > 0.99) & (y < 1.36) & (z > -0.95) & (z < 1.15)
  glass = g_rear | g_side
  rear = (name == 'body') & (nz < -0.45)
  lamp = ((name == 'body') & (y > 0.70) & (y < 0.88) &
          ((rear & (np.abs(x) > 0.46)) | ((np.abs(nx) > 0.45) & (z < -2.0))))
  plate = rear & (np.abs(x) < 0.22) & (y > 0.52) & (y < 0.67)
  bump = rear & (y < 0.49)
  alb[bump] = 0.48; alb[plate] = 0.95; alb[glass] = 0.20; alb[lamp] = 1.0; emi[lamp] = 0.22
  return alb, emi, glass, lamp

def truck_mat(name, x, y, z, nx, ny, nz):
  alb = np.full(x.shape, 0.82); emi = np.zeros(x.shape); glass = np.zeros(x.shape, bool)
  alb[name == 'wheel'] = 0.10; alb[name == 'bump'] = 0.30
  rear = (name == 'box') & (nz < -0.5)
  frame = rear & ((np.abs(x) > 1.13) | (y > 3.20) | (y < 0.60))
  seam = rear & (np.abs(x) < 0.025) & (y > 0.62)
  hinge = rear & (np.abs(np.abs(x)-0.32) < 0.03) & (y > 0.70) & (y < 3.10)
  alb[frame] = 0.62; alb[seam] = 0.32; alb[hinge] = 0.50
  lamp = (name == 'bump') | (rear & (y < 0.80) & (y > 0.62) & (np.abs(x) > 0.82) & (np.abs(x) < 1.10))
  lamp &= ~((name == 'bump') & (np.abs(x) < 0.80))
  alb[lamp] = 1.0; emi[lamp] = 0.22
  cabg = (name == 'cab') & (y > 1.55) & (y < 2.15) & ((nz > 0.5) | (np.abs(nx) > 0.6) & (z > 2.9))
  glass |= cabg; alb[cabg] = 0.20
  return alb, emi, glass, lamp

def moto_mat(name, x, y, z, nx, ny, nz):
  alb = np.full(x.shape, 0.75); emi = np.zeros(x.shape)
  alb[name == 'tire'] = 0.10; alb[name == 'torso'] = 0.55; alb[name == 'legs'] = 0.42; alb[name == 'arms'] = 0.55
  alb[name == 'helm'] = 0.88
  visor = (name == 'helm') & (nz > 0.3) & (y > 1.60)
  alb[visor] = 0.2
  lamp = name == 'tail'; alb[lamp] = 1.0; emi[lamp] = 0.25
  return alb, emi, (name == 'helm'), lamp

def ped_mat(name, x, y, z, nx, ny, nz):
  alb = np.full(x.shape, 0.65); emi = np.zeros(x.shape)
  alb[name == 'legs'] = 0.42; alb[name == 'head'] = 0.85; alb[name == 'arms'] = 0.6
  return alb, emi, np.zeros(x.shape, bool), np.zeros(x.shape, bool)

MODELS = {
  'car': (car_parts, car_mat, (-1.3, 1.3, -0.9, 2.2), 1.45),
  'truck': (truck_parts, truck_mat, (-1.7, 1.7, -1.4, 4.6), 3.3),
  'moto': (moto_parts, moto_mat, (-0.6, 0.6, -0.5, 2.1), 1.8),
  'ped': (ped_parts, ped_mat, (-0.5, 0.5, -0.2, 1.9), 1.75),
}

def render(kind, ppm=100, ss=3, elev=12.0, yaw=0.0, bounds=None, oblique=False, light=(-0.35, 0.90, -0.45),
           ambient=(0.20, 0.62, 0.30), tone=(40.0, 185.0), contrast=1.0, gloss=(0.55, 0.12)):
  """oblique: the car is not turned on the spot but seen off to one side by a camera that looks straight ahead: the
  picture plane stays upright and square to the car and the rays come in at elev (from above) and yaw (from the
  side, + from the right), so its rear stays level and only its side and roof show slanted, as a car in the next
  lane does from a forward camera. The picture plane passes through the model's origin.
  light: the direction toward the light (x right, y up, z ahead of the car); ambient: (base, diffuse, sky) weights;
  tone: (black level, range) of the grey out; contrast: the albedo's power (above 1 darkens glass, tyres, trim);
  gloss: the highlight's strength on glass and on paint."""
  parts, matf, b, H = MODELS[kind]
  if bounds: b = bounds
  e = math.radians(elev)
  if oblique:
    tx, ty = math.tan(math.radians(yaw)), math.tan(e)
    n = math.sqrt(tx*tx + ty*ty + 1.0)
    d = np.array([tx/n, -ty/n, 1.0/n]); u = np.array([0, 1.0, 0]); r = np.array([1.0, 0, 0])
    cy, sy_ = 1.0, 0.0
  else:
    cy, sy_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    d = np.array([0, -math.sin(e), math.cos(e)]); u = np.array([0, math.cos(e), math.sin(e)]); r = np.array([1.0, 0, 0])
  P = ppm*ss
  W, Hh = int((b[1]-b[0])*P), int((b[3]-b[2])*P)
  sx = b[0] + (np.arange(W)+0.5)/P; syv = b[3] - (np.arange(Hh)+0.5)/P
  SX, SY = np.meshgrid(sx, syv)
  ox = r[0]*SX + u[0]*SY - d[0]*15; oy = r[1]*SX + u[1]*SY - d[1]*15; oz = r[2]*SX + u[2]*SY - d[2]*15
  ox, oy, oz = ox.ravel(), oy.ravel(), oz.ravel()
  def local(x, y, z):  # world -> model (rotate by -yaw about y)
    return cy*x - sy_*z, y, sy_*x + cy*z
  t = np.zeros(ox.shape); hit = np.zeros(ox.shape, bool); act = np.ones(ox.shape, bool)
  for _ in range(220):
    idx = np.nonzero(act)[0]
    if idx.size == 0: break
    px, py, pz = ox[idx]+d[0]*t[idx], oy[idx]+d[1]*t[idx], oz[idx]+d[2]*t[idx]
    _, dist = parts(*local(px, py, pz))
    h = dist < 4e-4
    hit[idx[h]] = True
    t[idx] += np.maximum(dist, 1e-4)*0.8
    done = h | (t[idx] > 32)
    act[idx[done]] = False
  idx = np.nonzero(hit)[0]
  px, py, pz = ox[idx]+d[0]*t[idx], oy[idx]+d[1]*t[idx], oz[idx]+d[2]*t[idx]
  lx, ly, lz = local(px, py, pz)
  eps = 1e-3
  f = lambda a, b_, c: parts(a, b_, c)[1]
  nx = f(lx+eps, ly, lz)-f(lx-eps, ly, lz); ny = f(lx, ly+eps, lz)-f(lx, ly-eps, lz); nz = f(lx, ly, lz+eps)-f(lx, ly, lz-eps)
  nl = L(nx, ny, nz)+1e-12; nx, ny, nz = nx/nl, ny/nl, nz/nl
  dd, _ = parts(lx, ly, lz)
  keys = [k for k in dd if k != 'shell']
  stack = np.stack([dd[k] for k in keys]); name = np.array(keys)[np.argmin(stack, axis=0)]
  alb, emi, glass, lamp = matf(name, lx, ly, lz, nx, ny, nz)
  alb = alb ** contrast
  # world normal
  wx, wy, wz = cy*nx + sy_*nz, ny, -sy_*nx + cy*nz
  Ld = np.array(light, float); Ld /= np.linalg.norm(Ld)
  diff = np.maximum(wx*Ld[0]+wy*Ld[1]+wz*Ld[2], 0); hemi = 0.5+0.5*wy
  ao = 0.60 + 0.40*np.clip(ly/(0.75*H), 0, 1)
  shade = alb*(ambient[0] + ambient[1]*diff + ambient[2]*hemi)*ao + emi
  V = -d; Hv = Ld+V; Hv /= np.linalg.norm(Hv)
  spec = np.maximum(wx*Hv[0]+wy*Hv[1]+wz*Hv[2], 0)
  shade += np.where(glass, gloss[0]*spec**40, gloss[1]*spec**24)
  g = np.clip(tone[0] + tone[1]*np.clip(shade, 0, 1), 0, 240)
  img = np.zeros((Hh*W, 2)); img[idx, 0] = g; img[idx, 1] = 255
  lm = np.zeros(Hh*W); lm[idx[lamp]] = 255
  la = Image.fromarray(img[:, 1].reshape(Hh, W).astype(np.uint8))
  # premultiplied downsample
  pre = Image.fromarray((img[:, 0]*img[:, 1]/255).reshape(Hh, W).astype(np.uint8))
  size = (W//ss, Hh//ss)
  a_s = np.asarray(la.resize(size, Image.BOX)).astype(float)
  p_s = np.asarray(pre.resize(size, Image.BOX)).astype(float)
  gray = np.where(a_s > 0, np.clip(p_s*255/np.maximum(a_s, 1), 0, 255), 0)
  lamp_s = np.asarray(Image.fromarray(lm.reshape(Hh, W).astype(np.uint8)).resize(size, Image.BOX))
  rgba = np.dstack([gray, gray, gray, a_s]).astype(np.uint8)
  return Image.fromarray(rgba, 'RGBA'), Image.fromarray(lamp_s)

if __name__ == '__main__':
  import time
  for k in MODELS:
    t0 = time.time(); im, lm = render(k)
    bb = im.getbbox(); im.crop(bb).save(f'{k}.png'); lm.crop(bb).save(f'{k}_lamp.png')
    print(k, im.size, bb, round(time.time()-t0, 1), 's')
