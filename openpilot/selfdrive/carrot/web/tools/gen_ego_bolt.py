#!/usr/bin/env python3
"""Makes the Bolt EUV's model from our Traverse's: its body moved until it lies where photographs of a Bolt EUV have it, and painted anew.

  python3 openpilot/selfdrive/carrot/web/tools/gen_ego_bolt.py          (after gen_ego_traverse.py; half a minute)
(needs numpy, scipy and Pillow)

Points of the car were read off a press photograph of its side and photographs of its back and its face; none of them is in here. With the
wheelbase, the length, the width and the height of the car (2.675, 4.306, 1.77 and 1.616 m) the views are known to 1 to 2 cm. Its back is
painted with the picture the clusters have always drawn it as (ego_bolt.png), its lamps with what they add there (ego_bolt_lamp.png).
"""
from pathlib import Path

import numpy as np
from ego_kit import Camera, around, drawing, facing, field, inside, liner, normals, places, read, shifts, smooth, soft, stamp, wheel_parts, wheels_on, write
from PIL import Image, ImageDraw, ImageFont
from scipy import ndimage
from scipy.interpolate import RBFInterpolator

OUT = Path(__file__).resolve().parent.parent / 'assets/pretty'
SIDE = Camera((-.033, 14.3, .896), -90, 0, 3800., 750, 500)             # 1500 px wide, as the others
REAR = Camera((-8.878, 0, .957), 0, 1.012, 4190., 752, 562.5)
FRONT = Camera((6.003, 0, .829), 180, 1.011, 2592., 745, 562.5)
HUBS, HUB_Z, RADIUS, RIM = (1.286, -1.387), .320, .323, .232            # 215/50 R17
TRAVERSE = {'hubs': (1.595, -1.478), 'width': .885, 'height': .908, 'tail': (-1.9, -2.615, -2.153)}
# (where the photograph has it), (where the smaller Traverse has it)
SIDE_PAIRS = [
  ((183, 512), (199, 500)), ((240, 474), (240, 479)), ((300, 457), (300, 466)), ((400, 443), (400, 455)), ((438, 433), (462, 444)),
  ((500, 406), (511, 407)), ((550, 376), (560, 371)), ((600, 352), (605, 351)), ((662, 327), (671, 335)),
  ((690, 314), (784, 314)), ((742, 304), (804, 299)), ((800, 299), (850, 299)), ((960, 301), (1000, 302)), ((1092, 306), (1209, 316)), ((1160, 327), (1240,
  320)), ((1212, 338), (1270, 337)),
  ((1212, 347), (1254, 347)), ((1236, 390), (1270, 383)), ((1277, 421), (1289, 419)), ((1291, 426), (1307, 443)), ((1291, 456), (1307, 479)),
  ((1177, 437), (1232, 441)), ((1287, 500), (1309, 517)), ((1299, 540), (1309, 555)), ((1312, 582), (1312, 580)), ((1314, 612), (1314, 602)),
  ((1287, 659), (1289, 667)), ((1240, 670), (1231, 673)), ((1133, 549), (1133, 520)), ((1030, 640), (1027, 640)), ((1234, 640), (1247, 640)),
  ((1055, 580), (1050, 562)), ((1211, 580), (1232, 562)), ((376, 553), (393, 533)), ((276, 640), (290, 640)), ((481, 640), (497, 640)),
  ((300, 580), (318, 562)), ((453, 580), (470, 562)), ((169, 554), (171, 530)), ((179, 590), (179, 582)), ((176, 656), (162, 628)), ((187, 673), (176, 668)),
  ((238, 691), (259, 694)), ((700, 688), (700, 684)), ((523, 440), (541, 425)), ((580, 430), (592, 425)), ((551, 411), (566, 411)), ((551, 455), (566, 449)),
  ((590, 454), (610, 449)), ((800, 440), (800, 443)), ((960, 428), (984, 431)), ((820, 324), (802, 325)), ((600, 367), (628, 367)), ((660, 341), (677, 341)),
  ((1040, 337), (984, 331)), ((1143, 350), (1160, 334))]
REAR_PAIRS = [
  ((750, 153), (750, 123)), ((612, 160), (612, 126)), ((492, 174), (470, 134)), ((436, 191), (436, 150)), ((422, 212), (418, 178)), ((403, 241), (402, 214)),
  ((385, 278), (382, 262)), ((366, 311), (365, 302)), ((347, 344), (348, 340)), ((307, 371), (322, 392)), ((286, 400), (288, 408)), ((279, 430), (282, 430)),
  ((277, 441), (278, 476)), ((260, 498), (272, 512)), ((511, 143), (474, 117)), ((750, 183), (750, 174)), ((492, 184), (440, 176)), ((366, 358), (345, 346)),
  ((750, 345), (750, 355)), ((750, 441), (750, 446)), ((750, 551), (750, 604)), ((750, 615), (750, 696)), ((450, 615), (450, 696)), ((247, 650), (249, 604)),
  ((250, 724), (252, 716)), ((262, 850), (262, 850)), ((420, 890), (420, 893)), ((750, 893), (750, 895))]
FRONT_PAIRS = [
  ((750, 167), (750, 206)), ((475, 195), (466, 220)), ((520, 160), (533, 190)), ((385, 368), (374, 394)), ((750, 347), (750, 374)), ((430, 272), (418, 290)),
  ((286, 360), (273, 362)), ((327, 320), (327, 331)), ((327, 402), (327, 396)), ((750, 463), (750, 499)), ((400, 470), (400, 487)), ((300, 455), (281, 459)),
  ((285, 500), (270, 478)), ((250, 540), (254, 538)), ((235, 700), (234, 690)), ((240, 780), (238, 790)), ((297, 893), (290, 899)), ((750, 918), (750, 915))]
# (in the front photograph), how far ahead that is, after the side one: its corners are swept back more than the Traverse's
FACE = [((461, 513), 2.0), ((411, 484), 1.88), ((374, 515), 1.83), ((311, 502), 1.715), ((287, 498), 1.63), ((304, 458), 1.62), ((282, 545), 1.77), ((330,
  578), 1.83), ((369, 609), 1.90), ((346, 660), 1.87),
        ((284, 752), 1.845), ((299, 789), 1.85), ((264, 850), 1.78), ((745, 480), None), ((745, 600), None), ((745, 740), None), ((745, 860), None), ((600,
        560), None), ((600, 700), None), ((600, 840), None), ((470, 640), None), ((392, 740), None), ((444, 830), None)]
STILL = np.array([(x, .86, z) for x in (-.8, 0., .8) for z in (.35, .6, .9)])


def smaller(v):
  """The Traverse as long, wide and high as a Bolt EUV, its wheels where that has them."""
  (a, b), (x0, x1, end) = TRAVERSE['hubs'], TRAVERSE['tail']
  k = (HUBS[0] - HUBS[1]) / (a - b)
  x = k * (v[:, 0] - a) + HUBS[0]
  first = k * (x0 - a) + HUBS[0]
  x = np.where(v[:, 0] < x0, first + (v[:, 0] - x0) * (end - first) / (x1 - x0), x)
  return np.stack([x, v[:, 1] * TRAVERSE['width'], v[:, 2] * TRAVERSE['height']], 1)


def shaped(v, f):
  """The corners where a Bolt EUV has them."""
  push = None
  for _ in range(4):                              # what one view moves is seen elsewhere in the next
    at, by, of = [], [], []
    for i, (camera, pairs, box) in enumerate(((SIDE, SIDE_PAIRS, (140, 270, 1340, 760)), (REAR, REAR_PAIRS, (220, 90, 1280, 960)), (FRONT, FRONT_PAIRS,
      (210, 130, 1280, 960)))):
      a, _ = shifts(camera, v, f, pairs, box)
      now, z = camera(a if push is None else push(a))
      off = np.array([p for p, _ in pairs], float) - now
      at.append(a)
      by.append((off[:, :1] * camera.right - off[:, 1:] * camera.up / camera.up[2]**2) * z[:, None] / camera.f + (0 if push is None else push(a) - a))
      of.append(np.full(len(a), i))
      print(('side', 'rear', 'front')[i], f'{np.abs(off).mean():.1f} px off, at most {np.abs(off).max():.0f}', end='; ')
    print()
    at, by, of = np.concatenate(at), np.concatenate(by), np.concatenate(of)
    fields = [field(np.concatenate([at[m], more]), np.concatenate([by[m, k], np.zeros(len(more))]), w)
              for k, m, w, more in ((0, of == 0, (1., .15, 1.), at[:0]), (1, of > 0, (.6, 1., 1.), STILL), (2, of >= 0, (1., .45, 1.), at[:0]))]

    def push(p, fields=fields):
      d = np.stack([g(p * k) for g, k in fields], 1)
      d[:, 1] *= soft(np.abs(p[:, 1]), 0., .12)
      return p + d
  v = push(v)
  for _ in range(3):                              # along what one sees it from: its face stays as it is
    x0, y0 = 210, 130
    seen, _ = places(FRONT, v, f, (x0, y0, 1280, 960))
    at = np.array([seen[(b - y0) // 2, (a - x0) // 2] for (a, b), _ in FACE])
    far = np.array([(FRONT.eye[0] - (x or p[0])) / (FRONT.eye[0] - p[0]) - 1. for (_, x), p in zip(FACE, at, strict=True)])
    print('face', np.round(np.abs(far).max(), 3), end='; ')
    more, k = field(at, far, (0., 1., 1.), 1e-4)
    start = np.interp(v[:, 2], (.62, .80), (1.66, 1.42))
    v = v + (v - FRONT.eye) * (more(v * k) * np.clip((v[:, 0] - start) / (at[:, 0].mean() - start), 0., 1.2))[:, None]
  print()
  return v


# --- what it looks like --------------------------------------------------------------------------------------------------
NIGHT = .86                                       # what the clusters draw the skin with: what is new shall look as it is drawn
WHEEL_PX, TREAD_PX = 212, 18
BLACK, CLAD, GLASS, LED, CHROME = (21, 22, 25), (37, 39, 43), (33, 36, 41), (206, 210, 216), (176, 180, 187)
SEAM = (92, 96, 104, 190)
WINDOWS = [(460, 458), (489, 434), (550, 390.5), (600, 366.5), (650, 344.5), (700, 331), (750, 325), (801, 323), (950, 326), (1012, 334), (1071, 340.5),
  (1143, 349.5), (1206, 336),
           (1213, 338), (1212, 347), (1192, 357), (1278, 420), (1290, 426), (1214, 423), (1156, 376), (1145, 371), (1127, 373.5), (1087, 385), (1045, 398),
           (1000, 414.5), (963, 426), (930, 433), (801, 439.5), (700, 446), (581, 454.5), (501, 460.5), (469, 460.5)]
PANES = [[(556, 397), (600, 373), (650, 351), (700, 337), (750, 331), (804, 329), (791, 436), (700, 441), (581, 449), (540, 451), (533, 430)], [(476, 455),
  (516, 424), (508, 455)],
         [(846.5, 331), (950, 333), (1022, 341), (1045, 370), (1043, 396), (995, 413), (963, 423), (930, 430), (840.5, 434)]]
SILL = [(480, 668), (503, 663), (537, 659), (562, 648), (590, 640), (650, 636), (700, 632), (800, 627), (870, 622), (930, 623), (995, 635), (1030, 636),
  (1030, 720), (480, 720)]


def ring(x, y, r0, r1, a0, a1):
  a = np.radians(np.linspace(a0, a1, 40))
  return [(x + r * np.cos(t), y - r * np.sin(t)) for r, turn in ((r1, 1), (r0, -1)) for t in a[::turn]]


def wide(sheet, k, sigma):
  """sheet, drawn k times as large as the photograph, for sample(): r, g, b, a as 0..1."""
  return smooth(sheet, sigma).astype(np.float32), k


def shapes_at(k, shapes):
  return [(n, [(x * k, y * k) for x, y in p], c, *[w * k for w in more]) for n, p, c, *more in shapes]


def side_sheets():
  """What is on its side, as the photograph has it; the charging port, which is on the left only; and what the lamps add."""
  k, size = 3, (4500, 3000)
  arches = [('poly', ring(1133.4, 659, 60, 133, -20, 200), CLAD), ('poly', ring(375.8, 662, 60, 133, -20, 200), CLAD)]
  under = [('poly', SILL, CLAD), ('poly', [(480, 676), (1030, 676), (1030, 760), (480, 760)], BLACK), ('line', [(512, 676), (1020, 676)], BLACK, 1.5),
           ('poly', [(566, 666), (585, 657.5), (640, 653.5), (800, 647), (947, 641), (947, 643), (800, 650), (640, 657.5), (590, 663)], CHROME),
           # the bumpers
           ('poly', [(1225, 600), (1242, 594.5), (1312, 583.5), (1330, 580), (1330, 720), (1225, 720)], CLAD), ('poly', [(1312, 621), (1300, 632), (1286,
           657), (1292, 662), (1322, 640), (1322, 618)], (112, 115, 121)),
           ('poly', [(150, 655), (176, 657.5), (220, 659), (252, 671), (262, 690), (262, 760), (150, 760)], CLAD), ('poly', [(150, 676), (187, 677), (214,
           682), (238, 692), (238, 720), (150, 720)], (128, 131, 137))]
  seams = [('line', p, SEAM, 1.3) for p in (
    [(515, 417), (503.5, 456), (494, 495), (492, 527), (496, 570), (501.5, 620), (507, 655), (517, 676)], [(813, 436), (807, 495), (806.5, 553), (803.5,
    612), (804, 676)],
    [(1087, 385), (1123.5, 428), (1126, 441), (1117, 480), (1097, 533)], [(1237, 459), (1201, 541)], [(279, 507), (322, 540)], [(404, 469), (416, 458),
    (429, 444)])]
  glass = [('poly', WINDOWS, BLACK), *[('poly', p, GLASS) for p in PANES], ('line', [(828, 325), (813, 437)], (12, 13, 15), 1.6), ('line', [(1046, 338),
    (1087, 385)], (12, 13, 15), 1.3)]
  bonnet = [('poly', [(316, 484), (361, 474), (404, 468), (404, 471.5), (361, 478), (318, 488)], BLACK)]
  handles = []
  for x0, y0, x1, y1 in ((719.5, 471, 786, 496), (1020, 457, 1087.5, 481)):
    m = (y0 + y1) / 2
    handles += [('dot', [(x0, y0), (x1, y1)], (128, 132, 140)), ('dot', [(x0 + 1, y0 + .5), (x1 - 1, m + 5)], (190, 195, 203)), ('dot', [(x0 + 9, m + 1),
      (x1 - 9, y1 - 2)], (92, 96, 104)), ('line', [(x0 + 3, m + 1), (x1 - 3, m - 1)], (206, 210, 216), 1.6)]
  tail = [('poly', [(1177, 437), (1193, 429), (1209, 424), (1253, 422), (1300, 425), (1300, 456), (1278, 460), (1215, 458), (1195, 449)], (24, 15, 18))]
  red = [[(1200, 433), (1222, 429), (1256, 429), (1272, 431), (1300, 431.5), (1300, 437.5), (1270, 437), (1254, 433.5), (1222, 433.5), (1206, 437)], [(1300,
    443), (1300, 449.5), (1275, 450), (1262, 454), (1249, 454), (1258, 446.5), (1270, 443.5)]]
  tail += [('poly', [(1199, 439), (1219, 437), (1240, 453), (1222, 453.5)], (66, 15, 18)), ('poly', [(1219, 437), (1250, 437), (1256, 443), (1243, 453)],
    (58, 48, 52)), *[('poly', p, (104, 18, 22)) for p in red]]
  low = [('poly', [(1276, 554), (1286, 544), (1302, 542.5), (1302, 556)], (92, 14, 18))]
  day = [('line', [(198, 516.5), (232, 511), (260, 503)], LED, 4.2)]
  head = [('poly', [(190, 511), (222, 499), (259, 487.5), (316, 482.5), (317, 487), (283, 507.5), (199, 520)], BLACK), ('poly', [(203, 510), (262, 491),
    (306, 486), (262, 499), (203, 513)], (112, 117, 125)), ('poly', [(261, 509), (279, 495), (307, 487), (286, 505)], (196, 104, 26)), *day,
          ('poly', [(207, 560), (222, 545), (245, 530), (223, 560), (219, 581), (225, 617), (215, 601), (207, 577)], BLACK), ('dot', [(209, 558), (218,
          580)], (128, 133, 140)),
          ('poly', [(150, 540), (169, 549), (182, 521), (190, 521), (178, 552), (188, 622), (180, 626), (160, 600)], BLACK), ('poly', [(178, 645), (226,
          639), (240, 642), (176, 652)], (206, 211, 219))]
  arch_lines = [('line', ring(c, 661, 152, 152, a, b)[:40], (120, 125, 134, 110), 2.) for c, a, b in ((1133.4, 38, 150), (375.8, 32, 146))]
  everything = arch_lines + seams + glass + bonnet + handles + tail + low + under + arches + head
  port = drawing(size, 1, shapes_at(k, [('round', [(408.6, 482.6), (466.4, 540.4)], (110, 114, 122, 200), 15), ('round', [(410, 484), (465, 539)], (0, 0, 0,
    0), 13.6)]))
  lit = drawing(size, 1, shapes_at(k, [('poly', p, (255, 46, 40)) for p in red] + [(n, p, (255, 255, 248), w) for n, p, _, w in day]))
  light = wide(lit, k, 3.)[0]
  return (wide(drawing(size, 1, shapes_at(k, everything)), k, 1.8), wide(port, k, 1.5), (light[..., :3] * light[..., 3:], k))


def mirrored(shapes, middle):
  return shapes + [(kind, [(2 * middle - x, y) for x, y in p], *more) for kind, p, *more in shapes]


def bowtie(x, y, w, h, colour):
  p = [(-.42, -.22), (-.17, -.22), (-.15, -.5), (.17, -.5), (.15, -.22), (.5, -.22), (.42, .22), (.17, .22), (.15, .5), (-.17, .5), (-.15, .22), (-.5, .22)]
  return ('poly', [(x + a * w, y + b * h) for a, b in p], colour)


def front_sheet():
  """(what is on its face in the front photograph's pixels, the windscreen, what its lamps add)"""
  m, k, size = 745, 3, (4470, 3375)
  body = [('poly', [(283, 500), (m + 1, 463), (m + 1, 880), (240, 880)], (188, 193, 201)), ('poly', [(463, 509), (585, 515), (m + 1, 520), (m + 1, 562),
    (585, 552), (444, 536), (442, 527)], (158, 163, 172)),
          ('line', [(444, 536), (585, 552), (m + 1, 562)], (128, 133, 142), 2.), ('line', [(383, 474), (444, 466), (510, 464), (m + 1, 463)], (112, 116,
          124), 1.8), ('line', [(327, 445), (344, 463), (383, 474)], (112, 116, 124), 1.8),
          ('poly', [(252, 806), (299, 789), (420, 830), (444, 840), (600, 862), (m + 1, 866), (m + 1, 880), (255, 860)], (206, 211, 219))]
  day = [('line', [(311, 502), (374, 514), (439, 518), (453, 510)], LED, 5.), ('line', [(311, 502), (307, 486)], LED, 3.)]
  drl = [('poly', [(250, 500), (250, 462), (304, 458), (322, 454), (351, 470), (411, 484), (458, 505), (461, 513), (442, 527), (397, 522), (304, 506)],
    BLACK), ('poly', [(312, 470), (345, 476), (408, 491), (446, 508), (376, 508), (316, 494)], (118, 123, 131)),
         ('poly', [(250, 494), (250, 475), (305, 474), (309, 503)], (196, 104, 26)), *day]
  low = [('line', [(295, 563), (300, 594), (349, 602)], LED, 4.), ('line', [(297, 604), (292, 652)], LED, 3.)]
  lamp = [('poly', [(282, 545), (330, 578), (369, 609), (346, 660), (332, 682), (322, 710), (284, 752), (278, 745)], BLACK), ('dot', [(311, 611), (355,
    645)], (92, 97, 104)), ('dot', [(319, 616), (347, 640)], (156, 161, 168)), *low]
  grille = [('poly', [(472, 607), (m + 1, 610), (m + 1, 862), (600, 857), (444, 836), (435, 829), (392, 740), (400, 702), (444, 627)], BLACK), ('poly',
    [(500, 629), (m + 1, 632), (m + 1, 757), (571, 755), (416, 744), (411, 738), (412, 724), (472, 641)], (150, 154, 161))]
  for j in range(4):                              # the waves pressed into its panel
    y, x0 = 650 + 28 * j, (482, 460, 440, 424)[j]
    for colour, down in (((122, 126, 134), 0), ((176, 180, 187), 4)):
      grille.append(('line', [(x, y + down + 5 * ((round((x - 424) / 28) + j) % 2)) for x in range(x0, m + 28, 28)], colour, 2.5))
  grille += [('poly', [(424, 768), (540, 768), (553, 838), (446, 826)], (44, 46, 51)), *[('line', [(434 + 9 * i, 768), (462 + 6 * i, 826 - 17 * i), (m + 1,
    846 - 19 * i)], (66, 69, 75), 1.8) for i in range(4)]]
  below = [('poly', [(236, 846), (262, 852), (308, 836), (398, 849), (491, 859), (600, 866), (m + 1, 869), (m + 1, 960), (236, 960)], CLAD), ('poly', [(294,
    898), (306, 880), (398, 891), (454, 871), (600, 879), (m + 1, 888), (m + 1, 922), (600, 912), (491, 905), (398, 909)], (134, 137, 143)),
           ('line', [(306, 881), (398, 892), (454, 872), (600, 880), (m + 1, 889)], (196, 199, 205), 3.)]
  middle = [('round', [(578, 702), (912, 776)], (204, 207, 211), 5), bowtie(m, 550, 126, 47, CHROME), bowtie(m, 550, 111, 33, (18, 19, 22))]
  sheet = drawing(size, 1, shapes_at(k, mirrored(body + drl + lamp + grille + below, m) + middle))
  screen = drawing(size, 1, shapes_at(k, mirrored([('poly', [(470, 192), (560, 185), (m + 1, 183), (m + 1, 356), (560, 362), (382, 384)], BLACK), ('poly',
    [(486, 206), (560, 200), (m + 1, 198), (m + 1, 341), (560, 345), (405, 362)], GLASS)], m)))
  lit = drawing(size, 1, shapes_at(k, mirrored([(n, p, (255, 255, 255), w) for n, p, _, w in day + low], m)))
  return wide(sheet, k, 1.8), wide(screen, k, 1.8), (wide(lit, k, 3.)[0][..., 3:] * np.float32((1., 1., .97)), k)


# (in the rear photograph), (in the picture, three times as large), left half
PICTURE = [
  ((436, 191), (157, 252)), ((492, 176), (200, 254)), ((612, 164), (363, 254)), ((659, 183), (393, 270)), ((752, 183), (486, 272)), ((752, 172), (486,
  262)), ((366, 358), (122, 446)), ((605, 348), (330, 464)), ((752, 345), (486, 470)),
  ((300, 373), (62, 449)), ((285, 427), (40, 512)), ((277, 441), (38, 536)), ((355, 384), (118, 488)), ((355, 418), (118, 530)), ((499, 387), (255, 507)),
  ((464, 412), (236, 538)), ((464, 441), (236, 548)), ((357, 441), (120, 542)),
  ((752, 441), (486, 548)), ((694, 393), (433, 520)), ((752, 393), (486, 520)), ((357, 615), (126, 704)), ((531, 542), (310, 645)), ((752, 551), (486,
  652)), ((375, 593), (147, 685)), ((532, 593), (285, 687)),
  ((279, 648), (53, 712)), ((466, 628), (222, 715)), ((449, 660), (207, 738)), ((752, 615), (486, 718)), ((402, 720), (165, 785)), ((250, 724), (18, 766)),
  ((247, 650), (8, 650)), ((260, 498), (24, 580)),
  ((400, 812), (165, 856)), ((328, 885), (105, 895)), ((752, 812), (486, 856)), ((645, 838), (388, 879)), ((752, 893), (486, 912)), ((262, 860), (22, 850)),
  ((403, 241), (160, 306)), ((385, 278), (152, 340)), ((366, 311), (145, 376)), ((347, 344), (134, 420))]
TAIL = [[(300, 372), (309, 381), (322, 386.5), (353, 387.5), (353, 398.5), (306, 398.5), (293, 395), (250, 394), (250, 378), (296, 378)], [(353, 405.5),
  (353, 416.5), (318, 418.5), (309, 428), (250, 427), (250, 413), (290, 413), (304, 406)],
        [(357, 385), (500, 386), (482, 397), (357, 398)], [(357, 405), (458, 402.5), (482, 397), (464, 411), (446, 416), (357, 417.5)]]


def rear_sheet(picture, lamps):
  """The clusters' picture of its back as the rear photograph would have it; and what the lamps add."""
  a = np.asarray(picture.convert('RGBa').resize((972, 948), Image.Resampling.LANCZOS).convert('RGBA')).astype(np.float32) / 255.
  extra = np.asarray(lamps.convert('RGBA').resize((972, 948), Image.Resampling.LANCZOS)).astype(np.float32) / 255.
  extra = np.clip((extra[..., 3] * extra[..., :3].max(2) - .45) / .4, 0., 1.)
  firm = ndimage.binary_erosion(a[..., 3] > .99, iterations=5)
  r, c = ndimage.distance_transform_edt(~firm, return_distances=False, return_indices=True)
  rgb = a[..., :3][r, c]
  p = np.array(PICTURE, float)
  p = np.concatenate([p, np.stack([np.stack([1504 - p[:, 0, 0], p[:, 0, 1]], 1), np.stack([972 - p[:, 1, 0], p[:, 1, 1]], 1)], 1)])
  _, first = np.unique(p[:, 0], axis=0, return_index=True)
  way = RBFInterpolator(p[first, 0], p[first, 1], kernel='thin_plate_spline', smoothing=1.)
  k, (x0, y0, x1, y1) = 3, (220, 90, 1284, 960)
  y, x = np.mgrid[0:(y1 - y0) * k, 0:(x1 - x0) * k]
  step = 24
  gy, gx = np.meshgrid(np.arange(0, y.shape[0] + step, step), np.arange(0, y.shape[1] + step, step), indexing='ij')
  coarse = way(np.stack([gx.ravel() / k + x0, gy.ravel() / k + y0], 1)).reshape(*gx.shape, 2)
  at = [ndimage.map_coordinates(coarse[..., i], [y / step, x / step], order=1) for i in (1, 0)]
  sheet = np.stack([ndimage.map_coordinates(rgb[..., i], at, order=1, mode='nearest') for i in range(3)], -1)
  more = ndimage.map_coordinates(extra, at, order=1)
  # its upper lamps are finer than the picture has them
  here = lambda shapes: shapes_at(k, [(n, [(u - x0, w - y0) for u, w in q], *rest) for n, q, *rest in shapes])
  case = [('poly', [(230, 191), (450, 191), (424, 241), (407, 278), (391, 311), (371, 350), (360, 364), (230, 364)], (20, 22, 25)),
          ('poly', [(240, 369), (298, 369), (312, 378), (353, 381), (353, 440), (240, 440)], (25, 12, 16)), ('poly', [(357, 381), (508, 383), (497, 395),
          (470, 417), (445, 424), (357, 429)], (25, 12, 16)), ('line', [(355, 360), (355, 441)], (8, 8, 9), 2.)]
  drawn = smooth(drawing((sheet.shape[1], sheet.shape[0]), 1, here(mirrored(case + [('poly', q, (108, 17, 22)) for q in TAIL], 752))), 1.8)
  sheet += (drawn[..., :3] - sheet) * drawn[..., 3:]
  # and its name
  (l, t), (a, b) = ((u * k - x0 * k, w * k - y0 * k) for u, w in ((371, 581), (536, 604)))
  sheet[t:b, l:a] = np.linspace(0., 1., a - l)[None, :, None] * (sheet[t:b, a:a + 1] - sheet[t:b, l:l + 1]) + sheet[t:b, l:l + 1]
  word = Image.new('L', (1400, 170), 0)
  ImageDraw.Draw(word).text((20, 10), 'BOLT EUV', font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold Italic.ttf', 120), fill=255)
  word = np.asarray(word.crop(word.getbbox()).resize((157 * k, 13 * k), Image.Resampling.LANCZOS)).astype(np.float32)[..., None] / 255.
  spot = slice(t + 15, t + 15 + word.shape[0]), slice(l + 12, l + 12 + word.shape[1])
  sheet[spot] += (np.float32((74, 80, 90)) / 255. - sheet[spot]) * word
  strips = smooth(drawing((sheet.shape[1], sheet.shape[0]), 1, here(mirrored([('poly', q, (255, 255, 255)) for q in TAIL], 752))), 3.)[..., 3]
  v = y / k + y0
  red, white = np.array([1., .18, .16]), np.array([.92, .94, 1.])
  more = np.where((v < 230) | (v > 560), more, 0.)
  glow = np.maximum(strips, more)[..., None] * np.where(v[..., None] > 790, white, red)
  return sheet.astype(np.float32), glow.astype(np.float32), (x0, y0, k)


def wheel_picture(size):
  """Its outer face: 17 inches, five black openings between pairs of polished blades that lean backwards."""
  c, tyre, rim = size / 2, size / 2, size / 2 * RIM / RADIUS
  dot = lambda r, colour, x=c, y=c: ('dot', [(x - r, y - r), (x + r, y + r)], colour)
  at = lambda r, a: (c + r * np.cos(np.radians(a)), c - r * np.sin(np.radians(a)))
  silver, edge = (178, 180, 184), (112, 114, 119)
  shapes = [dot(tyre, (30, 31, 34)), dot(tyre * .93, (36, 37, 40)), dot(tyre * .90, (31, 32, 35)), dot(tyre * .80, (38, 39, 42)), dot(tyre * .785, (28, 29,
    32)), dot(rim, (86, 89, 95)), dot(rim * .97, (20, 21, 24)), dot(rim * .60, (12, 13, 15)), dot(rim * .42, (32, 34, 38))]
  for i in range(5):
    a = 72 * i
    shapes.append(('poly', [at(rim * r, t) for r, turn in ((.985, 1), (.90, -1)) for t in np.arange(a + 58, a + 112, 3)[::turn]], silver))
    for start, end, lean in ((142, 108, 12), (68, 60, -3)):
      r = np.linspace(.27, .95, 12)
      bend = a + start + (end - start) * ((r - .27) / .68)**.75
      half = np.degrees(np.interp(r, [.27, .5, .8, .95], [.020, .035, .055, .085]) / r)
      blade = [at(rim * q, t + h) for q, t, h in zip(r, bend, half, strict=True)] + [at(rim * q, t - h) for q, t, h in list(zip(r, bend, half,
        strict=True))[::-1]]
      shapes += [('poly', blade, silver), ('line', blade[:12] if lean > 0 else blade[12:], edge, size * .006)]
    shapes.append(dot(rim * .05, (150, 153, 159), *at(rim * .25, a + 102)))
  shapes += [dot(rim * .15, (26, 27, 30)), bowtie(c, c, rim * .2, rim * .075, (156, 160, 166))]
  return np.asarray(drawing((size, size), 4, shapes).convert('RGB')).astype(float) / 255.


def tread_picture(w, h):
  shapes = [('poly', [(0, 0), (w, 0), (w, h), (0, h)], (33, 34, 37))]
  shapes += [('line', [(x, 0), (x + 5, h * .28)], (17, 18, 20), 2.5) for x in range(0, w, 11)] + [('line', [(x, h), (x + 5, h * .72)], (17, 18, 20),
    2.5) for x in range(5, w, 11)]
  shapes += [('line', [(0, h * y), (w, h * y)], (14, 15, 17), h * .06) for y in (.30, .50, .70)]
  return np.asarray(drawing((w, h), 4, shapes).convert('RGB')).astype(float) / 255.


def sample(sheet, x, y):
  picture, k = sheet
  return np.stack([ndimage.map_coordinates(picture[..., i], [y * k, x * k], order=1, mode='nearest') for i in range(picture.shape[-1])], -1)


def paint(p, out):
  """Its white where the light of the clusters' other pictures falls on it."""
  high = np.interp(out[:, 2], [-1., -.5, -.1, .12, .4, .6, .9, 1.], [118., 150., 160., 166., 182., 198., 226., 232.])
  high += 42. * soft(out[:, 0], .3, .8) * (1. - soft(out[:, 2], .1, .55))
  y = SIDE(p * (1, 0, 1) + np.abs(p) * (0, 1, 0))[0][:, 1]
  low = np.interp(y, [430., 462., 492., 520., 556., 585., 612., 640.], [216., 212., 198., 181., 169., 174., 166., 156.])
  a = soft(np.abs(out[:, 1]), .55, .85)
  return np.clip((high * (1. - a) + low * a)[:, None] + (-4., 0., 9.), 0., 255.) / 255.


def evened(v, f, n, turns=5):
  """The normals without the small dents that the car it was made from had."""
  _, same = np.unique(np.round(v, 4), axis=0, return_inverse=True)
  same = same.ravel()
  edges = np.concatenate([same[f[:, [0, 1]]], same[f[:, [1, 2]]], same[f[:, [2, 0]]]])
  m = np.zeros((same.max() + 1, 3))
  m[same] = n
  for _ in range(turns):
    s = m.copy()
    near = (m[edges[:, 0]] * m[edges[:, 1]]).sum(1) > .75
    for a, b in ((0, 1), (1, 0)):
      for i in range(3):
        np.add.at(s[:, i], edges[near, a], m[edges[near, b], i])
    m = s / np.maximum(np.linalg.norm(s, axis=1), 1e-9)[:, None]
  return m[same]


def main():
  head, old, uv, shine, f = read(OUT / 'ego_traverse_mesh.bin')
  f = f[~((np.abs(np.abs(old[f][..., 1]) - .72) < .002).all(1) & (shine[f] == 0).all(1))]      # not what is dark behind its wheels
  was = smaller(old)
  new = shaped(was, f)
  f = facing(new, f)
  n = normals(new, f)
  calm = evened(new, f, n)

  before = np.asarray(Image.open(OUT / 'ego_traverse_skin.jpg').convert('RGB')).astype(float) / 255.
  size = before.shape[0]
  skin, glow, known, dull = np.zeros_like(before), np.zeros_like(before), np.zeros((size, size), bool), np.zeros((size, size))
  side, port, side_lit = side_sheets()
  front, screen, front_lit = front_sheet()
  art = Path(__file__).resolve().parents[2] / 'cluster/assets/layout2_vehicles'
  rear, rear_lit, (rx, ry, rk) = rear_sheet(Image.open(art / 'ego_bolt.png'), Image.open(art / 'ego_bolt_lamp.png'))
  hubs = np.array([(x, HUB_Z) for x in HUBS])

  def lay(x, y, c, much, matt=True):
    much = np.clip(much, 0., 1.)[:, None]
    skin[y, x] = skin[y, x] * (1. - much) + np.clip(c / NIGHT, 0., 1.) * much
    if matt:
      dull[y, x] = np.maximum(dull[y, x], much[:, 0])

  for t in f:
    x, y, share = inside(uv[t] * size - .5)
    on = (x >= 0) & (y >= 0) & (x < size) & (y < size)
    x, y, share = x[on], y[on], share[:, on]
    if not len(x):
      continue
    known[y, x] = True
    p, out, real = share.T @ new[t], share.T @ calm[t], share.T @ n[t]
    out, real = (a / np.maximum(np.linalg.norm(a, axis=1), 1e-9)[:, None] for a in (out, real))
    wide_, beside = np.abs(p[:, 1]), np.abs(real[:, 1])
    skin[y, x] = paint(p, out)
    if (np.abs(old[t, 1]) < .075).all() and old[t, 2].max() > 1.727 and (old[t, 0] < -1.55).all() and (old[t, 0] > -2.).all():      # the aerial
      skin[y, x], dull[y, x] = np.array([.10, .11, .125]) + .08 * np.clip(out[:, 2:], 0., 1.), 1.
      continue
    if new[t, 2].min() > 1.50 and before[y, x].mean() < .35 and wide_.min() > .42 and new[t, 0].min() > -1.45 and new[t, 0].max() < .45:      # the rails
      skin[y, x], dull[y, x] = np.array([.30, .315, .34]) + .22 * np.clip(real[:, 2:], 0., 1.), 1.
      continue
    if new[t, 2].min() > 1.02 and new[t, 2].max() < 1.27 and wide_.min() > .77 and new[t, 0].min() > .3 and new[t, 0].max() < 1. and before[y,
      x].mean() < .5:      # the mirrors
      lay(x, y, np.tile(np.array(BLACK) / 255., (len(x), 1)), 1. - soft(p[:, 2], 1.088, 1.098))
      lay(x, y, np.tile(np.array((74, 79, 87)) / 255., (len(x), 1)), soft(-real[:, 0], .75, .85))
      continue
    around_hub = np.hypot(p[:, :1] - hubs[:, 0], p[:, 2:] - hubs[:, 1]).min(1)
    q = SIDE(p * (1, 0, 1) + np.abs(p) * (0, 1, 0))[0]
    face, back = soft(real[:, 0], .30, .50) * (p[:, 0] > 1.45), soft(-real[:, 0], .46, .60) * soft(-p[:, 0], 1.10, 1.25)
    face, back = face * (around_hub > .47), back * (around_hub > .47)      # not what is folded into its wheel arches
    face, back = np.where((p[:, 0] > 1.9) & (p[:, 2] < .79) & (beside < .5), 1., face), np.where((p[:, 0] < -1.9) & (p[:, 2] < 1.2) & (beside < .5), 1.,
      back)      # and what is folded there
    if new[t, 0].min() > -.2 and new[t, 2].min() > 1.05:       # the windscreen
      u = FRONT(p)[0]
      c = sample(screen, u[:, 0], u[:, 1])
      lay(x, y, c[:, :3], c[:, 3] * soft(real[:, 0], .20, .32) * (1. - soft(beside, .70, .85)), False)
    # what is on its sides
    c = sample(side, q[:, 0], q[:, 1])
    turned = np.where(q[:, 1] < 350, soft(beside, .50, .68), soft(beside, .22, .40))
    on_side = c[:, 3] * turned * (wide_ > .42) * (1. - face) * (1. - back)
    lay(x, y, c[:, :3], on_side, False)
    dull[y, x] = np.maximum(dull[y, x], on_side * (q[:, 1] > 462))
    glow[y, x] = np.maximum(glow[y, x], sample(side_lit, q[:, 0], q[:, 1]) * (soft(beside, .22, .40) * (wide_ > .5) * (1. - face) * (1. - back))[:, None])
    if new[t, 1].min() > .5:
      c = sample(port, q[:, 0], q[:, 1])
      lay(x, y, c[:, :3], c[:, 3] * soft(beside, .4, .6))
    if new[t, 0].min() > 1.40:                    # its face
      u = FRONT(p)[0]
      c = sample(front, u[:, 0], u[:, 1])
      lay(x, y, c[:, :3], c[:, 3] * face)
      glow[y, x] = np.maximum(glow[y, x], sample(front_lit, u[:, 0], u[:, 1]) * face[:, None])
    if new[t, 0].max() < -1.0:                    # its back
      u = REAR(p)[0] - (rx, ry)
      lay(x, y, sample((rear, rk), u[:, 0], u[:, 1]), back * soft(u[:, 1] + ry, 170., 176.))
      glow[y, x] = np.maximum(glow[y, x], sample((rear_lit, rk), u[:, 0], u[:, 1]) * back[:, None])
    dark = (around_hub < .392) & (wide_ > .45) | (around_hub < .47) & (wide_ > .45) & (wide_ < .79) | (real[:, 2] < -.6) & (p[:, 2] < .45) & (p[:,
      0] < 1.6) | (around_hub < .466) & (wide_ > .45) & (beside < .55) | (np.maximum(beside, np.abs(real[:, 0])) < .5) & (p[:, 2] < .36)
    skin[y[dark], x[dark]], glow[y[dark], x[dark]], dull[y[dark], x[dark]] = .035, 0., 1.

  # the wheels and their treads have places that nothing uses
  taken, keep = ndimage.binary_dilation(known, iterations=3), known.copy()
  spots, quick = wheels_on(skin, taken, keep, wheel_picture(WHEEL_PX), tread_picture(WHEEL_PX, TREAD_PX))
  for picture in (skin, glow):
    around(picture, keep, 5)
  Image.fromarray(np.uint8(np.round(np.clip(skin, 0, 1) * 255))).save(OUT / 'ego_bolt_skin.jpg', quality=90, subsampling=0, optimize=True)
  Image.fromarray(np.uint8(np.round(np.clip(glow, 0, 1) * 255))).save(OUT / 'ego_bolt_glow.png', optimize=True)

  spot = np.clip((uv * size).astype(int), 0, size - 1)
  seen = skin[spot[:, 1], spot[:, 0]]
  shine = np.where(dull[spot[:, 1], spot[:, 0]] > .5, .10, np.where(seen.max(1) < .35, .12, .42))
  steps = np.array([(a, b, 8 - a - b) for a in range(9) for b in range(9 - a)]) / 8
  at = np.clip((np.einsum('kc,tcd->tkd', steps, uv[f]) * size).astype(int), 0, size - 1)
  lit = glow.max(2)[at[..., 1], at[..., 0]].max(1) > .03
  x, y, z = new[f].mean(1).T
  black = spots[1][:2] - 1.5 / size
  lv, ln, lf = liner(hubs, .66, .385, .15)
  body = {'v': np.concatenate([new, lv]), 'n': np.concatenate([n, ln]), 'uv': np.concatenate([uv, np.tile(black, (len(lv), 1))]),
    'shine': np.concatenate([shine, np.zeros(len(lv))])}
  parts = [{**body, 'name': 'body', 'f': np.concatenate([f, lf + len(new)])}]
  behind = lit & (x < -1.)
  # its upper lamps are for driving; it brakes and turns with the lower ones, and reverses with the one between them
  for name, mine in (('left', behind & (z > .45) & (z < .87) & (y > 0)), ('right', behind & (z > .45) & (z < .87) & (y < 0)), ('brake', behind & (z > 1.3)),
    ('tail', behind & (z > .87) & (z < 1.3)),
                     ('reverse', behind & (z < .45)), ('head', lit & (x > 1.))):
    parts.append({**body, 'name': name, 'lamp': name, 'f': f[mine]})
  parts += wheel_parts(HUBS, .863, HUB_Z, RADIUS, RIM, .215, spots)
  listed = write(OUT / 'ego_bolt_mesh.bin', {**head, 'length': 4.306, 'width': 1.77, 'height': 1.616, 'skin': 'ego_bolt_skin.jpg',
    'glow': 'ego_bolt_glow.png', 'quick': quick, 'stamp': stamp(OUT / 'ego_bolt_skin.jpg', OUT / 'ego_bolt_glow.png')}, parts)
  print({p['name']: p['triangles'] for p in listed}, *((p.name, p.stat().st_size) for p in sorted(OUT.glob('ego_bolt_[msg]*'))))


if __name__ == '__main__':
  main()
