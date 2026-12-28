#!/usr/bin/env python3
"""Makes our Traverse's model as the real 2023 Redline is, and its wheels able to turn. Run it once on what gen_ego_mesh.py has written:

  python3 openpilot/selfdrive/carrot/web/tools/gen_ego_traverse.py <picture.png>
(needs numpy, scipy and Pillow; half a minute. The picture is the user's own of its back, 2000 x 2000, as gen_layout2_ego_sprite.py has it.)

Points of the car were read off photographs of it from the side, from behind and from ahead (press photographs of a 2022 RS and a High
Country, whose bodies are the same; none of them is in here), and where the model has them in the same view. With the wheelbase, the
length, the height and the width of the car (3.073, 5.23, 1.78 and 2.00 m) the views are known to 1 to 3 cm.
"""
import sys
from pathlib import Path

import numpy as np
from ego_kit import Camera, around, drawing, field, hidden, inside, liner, normals, read, shifts, smooth, soft, stamp, wheel_parts, wheels_on, write
from PIL import Image, ImageFont, ImageDraw
from scipy import ndimage
from scipy.interpolate import RBFInterpolator

OUT = Path(__file__).resolve().parent.parent / 'assets/pretty'
SIDE = Camera((.0585, 13.27, 1.446), -90, 0, 3802., 950, 633)           # 1900 px wide
REAR = Camera((-6.97, 0, 1.71), 0, 8.46, 4530., 1505, 1000)             # 3000 px wide
FRONT = Camera((7.47, 0, 1.43), 180, 4.44, 4760., 1497, 1000)
HUBS, HUBS_WERE, HUB_Z = (1.595, -1.478), (1.627, -1.446), .39
# (where the photograph has it), (where the model had it)
SIDE_PAIRS = [
  ((400, 724), (400, 711)), ((300, 747), (300, 739)), ((500, 711), (500, 701)), ((246, 770), (246, 762)), ((583, 698), (574, 691)),
  ((700, 627), (690, 630)), ((832, 570), (840, 567)), ((1000, 552), (1000, 558)), ((1610, 576), (1637, 581)), ((1658, 677), (1657, 684)),
  ((1692, 710), (1716, 714)), ((1692, 746), (1718, 763)), ((1550, 704), (1558, 714)), ((1640, 750), (1634, 763)), ((1698, 800), (1717, 832)),
  ((1688, 860), (1719, 889)), ((1600, 898), (1592, 926)), ((1705, 908), (1731, 918)), ((1690, 950), (1724, 980)), ((1565, 975), (1562, 997)),
  ((375, 768), (371, 757)), ((300, 806), (300, 796)), ((288, 864), (263, 854)), ((288, 944), (262, 934)), ((213, 900), (216, 905)),
  ((242, 992), (247, 993)), ((345, 857), (331, 848)), ((632, 800), (625, 800)), ((630, 930), (625, 935)), ((975, 800), (967, 800)), ((978, 702), (975, 705)),
  ((975, 915), (967, 918)), ((1327, 760), (1315, 760)), ((1232, 569), (1232, 572)), ((1290, 650), (1289, 656)), ((1200, 692), (1212, 695)),
  ((1325, 571), (1323, 574)), ((1440, 673), (1449, 681)), ((918, 747), (908, 742)), ((1267, 733), (1256, 732)), ((475, 801), (465, 798)),
  ((1425, 789), (1415, 799)), ((975, 552), (957, 555)), ((1513, 555), (1527, 557)), ((1200, 536), (1200, 532)), ((1475, 737), (1468, 740)),
  ((707, 694), (690, 690)), ((332, 900), (326, 900)), ((620, 900), (618, 900)), ((1283, 900), (1262, 905)), ((1570, 890), (1566, 900))]
REAR_PAIRS = [
  ((945, 384), (882, 414)), ((1500, 387), (1500, 409)), ((1200, 390), (1200, 414)), ((960, 336), (902, 377)), ((1500, 293), (1500, 313)),
  ((1003, 335), (1005, 338)), ((1062, 270), (1068, 262)), ((782, 714), (750, 741)), ((1500, 739), (1500, 742)), ((1000, 732), (1000, 745)), ((872, 560),
  (822, 560)),
  ((1500, 838), (1500, 857)), ((1500, 903), (1500, 952)), ((1135, 838), (1097, 860)), ((1080, 903), (1050, 953)), ((960, 955), (885, 1008)),
  ((735, 800), (700, 802)), ((705, 945), (690, 1000)), ((825, 815), (762, 835)), ((820, 958), (751, 1012)), ((805, 1150), (752, 1190)), ((805, 1290), (753,
  1393)),
  ((1500, 1353), (1500, 1444)), ((845, 1331), (780, 1412)), ((1165, 905), (1120, 955)), ((1065, 1080), (1005, 1185)), ((1200, 1120), (1200, 1190)),
  ((1500, 1197), (1500, 1254)), ((740, 1296), (722, 1409)), ((690, 1338), (672, 1440)), ((775, 1395), (755, 1498)), ((1500, 1420), (1500, 1522)),
  ((925, 1490), (832, 1606)), ((1105, 1506), (1045, 1629)), ((925, 1612), (848, 1735)), ((1000, 1552), (900, 1666)), ((1125, 1552), (1045, 1672)),
  ((1125, 1612), (1055, 1745)), ((1500, 1650), (1500, 1728))]
FRONT_PAIRS = [
  ((1025, 488), (1036, 480)), ((1500, 487), (1500, 457)), ((880, 795), (858, 807)), ((1500, 817), (1500, 772)), ((1200, 812), (1200, 776)),
  ((810, 1040), (806, 1019)), ((735, 1005), (722, 1003)), ((975, 1092), (962, 1030)), ((690, 1125), (692, 1104)), ((915, 1165), (864, 1130)),
  ((1500, 1107), (1500, 1029)), ((1500, 1215), (1500, 1150)), ((925, 1175), (874, 1152)), ((1050, 1420), (1015, 1408)), ((1500, 1458), (1500, 1438)),
  ((700, 1291), (690, 1286)), ((848, 1405), (843, 1405)), ((800, 1491), (800, 1514)), ((700, 1491), (693, 1508)), ((1000, 1506), (985, 1507)),
  ((1500, 1530), (1500, 1512)), ((1500, 1743), (1500, 1757)), ((930, 1567), (930, 1577)), ((790, 700), (790, 688)), ((705, 757), (700, 754))]
STILL = np.array([(x, .97, z) for x in (-1., 0., 1.) for z in (.4, .7, 1.0)])      # the doors are as wide as they are


def shaped(v, f):
  """The corners where the real car has them."""
  v = v + (HUBS[0] - HUBS_WERE[0], 0, 0)
  moved = v
  for turn in range(3):                           # what one view moves is seen elsewhere in the next
    at, by, of = [], [], []
    for i, (camera, pairs, box) in enumerate(((SIDE, SIDE_PAIRS, (150, 480, 1800, 1120)), (REAR, REAR_PAIRS, (560, 200, 2450, 1800)), (FRONT, FRONT_PAIRS,
      (560, 360, 2450, 1820)))):
      a, b = shifts(camera, v, f, pairs, box)
      at.append(a)
      # that far it has come already
      now, z = camera(a if turn == 0 else push(a))
      want = np.array([p for p, _ in pairs], float)
      off = want - now
      by.append((off[:, :1] * camera.right - off[:, 1:] * camera.up / camera.up[2]**2) * z[:, None] / camera.f + (0 if turn == 0 else push(a) - a))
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
    moved = push(v)
  return moved


# --- what it looks like --------------------------------------------------------------------------------------------------
NIGHT = .86                                       # what the clusters draw the skin with: what is new shall look as it is drawn
PAINT = 1.10, np.array([1., 1.03, 1.075])          # the model's paint was a little dark, and its white is the picture's
FACE_LIGHT, TINT = (.90, .62), np.array([.94, .97, 1.03])      # the light on its back, as in gen_layout2_ego_sprite.py
LENS_OFF = np.array([.30, .19, .21])
# (in the rear photograph), (in the user's picture, 1932 px wide), left half
PICTURE = [
  ((942, 372), (549, 630)), ((975, 387), (585, 655)), ((1130, 390), (670, 662)), ((1300, 389), (800, 665)), ((1500, 388), (966, 666)), ((1500, 420), (966,
  692)), ((1200, 420), (735, 692)), ((780, 715), (443, 885)), ((1500, 740), (966, 924)), ((1500, 838), (966, 1001)), ((1500, 903), (966, 1050)),
  ((1135, 838), (690, 998)), ((960, 955), (565, 1077)), ((735, 800), (391, 908)), ((703, 945), (378, 1050)), ((825, 815), (474, 970)), ((820, 958), (471,
  1075)),
  ((1080, 903), (655, 1043)), ((805, 1290), (470, 1305)), ((845, 1331), (495, 1325)), ((1500, 1355), (966, 1347)), ((1365, 1357), (860, 1350)), ((1400,
  1405), (885, 1383)),
  ((1165, 905), (720, 1048)), ((1065, 1080), (650, 1180)), ((1120, 1165), (690, 1220)), ((1500, 1195), (966, 1245)), ((805, 1155), (470, 1215)), ((1500,
  1120), (966, 1190)),
  ((690, 1338), (365, 1325)), ((740, 1297), (408, 1300)), ((925, 1490), (540, 1430)), ((1105, 1508), (675, 1445)), ((925, 1550), (535, 1475)), ((1125,
  1615), (675, 1528)),
  ((1500, 1650), (966, 1526)), ((740, 1590), (400, 1470)), ((676, 1080), (330, 1090)), ((655, 1330), (340, 1300)), ((660, 1480), (365, 1440)), ((905, 480),
  (513, 712)), ((872, 560), (472, 775)), ((830, 640), (450, 832))]
FIN = np.array([(-1.85, -.06, 1.71), (-1.65, .06, 1.85)])      # m, where the model had it
WHEEL_PX, TREAD_PX = 212, 18                      # how large the wheels' picture is in the skin
DARK, GLOSS, TRIM, LED = (24, 25, 28), (30, 32, 36), (52, 55, 61), (206, 210, 216)


def mirrored(shapes, middle):
  return shapes + [(kind, [(2 * middle - x, y) for x, y in p], *more) for kind, p, *more in shapes]


def bowtie(x, y, w, h, colour):
  p = [(-.42, -.22), (-.17, -.22), (-.15, -.5), (.17, -.5), (.15, -.22), (.5, -.22), (.42, .22), (.17, .22), (.15, .5), (-.17, .5), (-.15, .22), (-.5, .22)]
  return ('poly', [(x + a * w, y + b * h) for a, b in p], colour)


def front_sheet():
  """(what is drawn on its face in the front photograph's pixels, what its lamps add)"""
  m = 1497
  white = [('poly', [(600, 1000), (735, 1004), (812, 1040), (930, 1081), (1000, 1097), (1200, 1102), (m + 1, 1109), (m + 1, 1540), (600, 1540)], (182, 187,
    195)), ('poly', [(600, 1440), (m + 1, 1440), (m + 1, 1540), (600, 1540)], (166, 171, 179))]
  face = [
    # headlamp: a dark case, silver inside, a band of light along its outer and lower edge
    ('poly', [(735, 1003), (760, 1019), (812, 1040), (870, 1061), (930, 1080), (982, 1092), (958, 1118), (922, 1160), (915, 1170), (850, 1158), (760, 1138),
    (690, 1126), (696, 1098), (712, 1048), (727, 1010)], DARK),
    ('poly', [(742, 1018), (800, 1049), (880, 1077), (948, 1088), (902, 1136), (850, 1131), (780, 1118), (728, 1106), (728, 1080)], (138, 143, 150)),
    ('poly', [(766, 1052), (822, 1072), (912, 1087), (884, 1117), (800, 1103)], (92, 97, 104)),
    ('line', [(790, 1068), (850, 1086), (905, 1090)], (190, 195, 202), 4),
    # grille: all black, a bar with the badge, honeycomb above and below it
    ('poly', [(982, 1092), (1020, 1097), (1200, 1102), (m + 1, 1109), (m + 1, 1462), (1200, 1452), (1075, 1440), (1036, 1428), (1000, 1370), (960, 1275),
    (922, 1176), (915, 1166)], (15, 16, 19))]
  lamps = [('line', [(735, 1020), (737, 1072), (752, 1099), (800, 1113), (892, 1129), (942, 1088)], LED, 13)]
  def comb(top, count, left, right, high):
    out = []
    for j in range(count + 1):
      line, up = [], j % 2
      x = m - 6 * 86
      while x <= m:
        dy = high * (.30 if (round((x - m) / 86) + up) % 2 else -.30)
        for q in (x - 24, x + 24):
          y = top + high * j + dy + (q - m) * .045
          line.append((q, y))
        x += 86
      out.append(('line', [(x, y) for x, y in line if left(y) < x < right], (74, 78, 86), 6))
    return out
  grille = comb(1262, 4, lambda y: 962 + (y - 1200) * .42, m + 30, 42) + comb(1133, 0, lambda y: 1030, m + 30, 30)
  bar = [('poly', [(915, 1150), (1200, 1168), (m + 1, 1184), (m + 1, 1232), (1200, 1216), (924, 1186)], GLOSS), ('line', [(918, 1152), (1200, 1170), (m + 1,
    1186)], (120, 125, 133), 4),
         ('line', [(928, 1185), (1200, 1214), (m + 1, 1230)], (84, 88, 96), 3), ('line', [(978, 1208), (1058, 1414)], (82, 87, 95), 13)]
  fog = [('poly', [(676, 1286), (716, 1288), (810, 1318), (832, 1350), (852, 1402), (842, 1432), (818, 1472), (797, 1496), (680, 1498)], DARK),
         ('dot', [(716, 1330), (788, 1402)], (58, 61, 66)), ('dot', [(732, 1346), (772, 1386)], (128, 133, 140)),
         *[('line', [(712, 1424 + 17 * i), (830 - 9 * i, 1431 + 17 * i)], (64, 67, 73), 5) for i in range(4)],
         ('poly', [(650, 1496), (700, 1500), (800, 1524), (930, 1556), (918, 1590), (800, 1558), (650, 1526)], (186, 190, 197))]
  lamps += [('line', [(691, 1490), (690, 1304), (706, 1300), (803, 1324)], LED, 15)]
  low = [('poly', [(600, 1522), (650, 1526), (800, 1558), (918, 1590), (842, 1716), (840, 1800), (600, 1800)], GLOSS), ('line', [(700, 1590), (840, 1622)],
    (88, 92, 99), 7),
         ('poly', [(842, 1716), (960, 1536), (992, 1509), (1100, 1509), (m + 1, 1531), (m + 1, 1800), (842, 1800)], TRIM), ('poly', [(842, 1716), (1100,
         1722), (m + 1, 1732), (m + 1, 1800), (842, 1800)], (36, 38, 42)),
         ('poly', [(1092, 1602), (1118, 1583), (m + 1, 1594), (m + 1, 1704), (1130, 1692), (1094, 1656)], (14, 15, 17)),
         *[('line', [(1104, 1612 + 21 * i), (m + 1, 1621 + 21 * i)], (58, 61, 67), 6) for i in range(4)]]
  plate = [('round', [(m - 262, 1512), (m + 262, 1622)], (204, 207, 211), 8)]
  badge = [bowtie(m, 1212, 246, 88, (196, 200, 206)), bowtie(m, 1212, 216, 62, (18, 19, 22))]
  size = (2994, 2000)
  sheet = drawing(size, 1, mirrored(white + low + face + grille + bar + fog + lamps, m) + plate + badge)
  lit = drawing(size, 1, mirrored([(k, p, (255, 255, 255), w) for k, p, _, w in lamps], m))
  return smooth(sheet, 1.6), smooth(lit, 1.6)[..., 3:] * (1., 1., .97)


def side_sheet():
  """The lamps from the side, and what they add."""
  red, off = (255, 46, 40), (96, 17, 20)
  upper = [(1580, 706), (1648, 706), (1665, 710), (1682, 715), (1700, 720), (1700, 727), (1668, 722), (1655, 720), (1645, 714), (1588, 713)]
  lower = [(1632, 742), (1645, 738), (1655, 729), (1668, 727), (1700, 731), (1700, 740), (1670, 742), (1642, 746)]
  tail = [('poly', [(1548, 706), (1560, 700), (1620, 699), (1662, 700), (1688, 705), (1704, 712), (1704, 744), (1680, 746), (1650, 749), (1636, 752), (1620,
    738), (1600, 730), (1570, 721), (1553, 712)], (30, 18, 21)),
          ('poly', upper, off), ('poly', lower, off), ('poly', [(1603, 720), (1622, 720), (1638, 729), (1644, 735), (1630, 732)], (62, 15, 18))]
  led = [('line', [(262, 803), (302, 801), (345, 785), (370, 770)], LED, 4), ('line', [(284, 866), (285, 940)], LED, 6), ('line', [(258, 866), (284, 865)],
    LED, 4)]
  head = [('poly', [(205, 806), (240, 806), (310, 812), (330, 830), (322, 944), (205, 944)], (168, 173, 180)), ('poly', [(228, 810), (238, 795), (290, 778),
    (377, 765), (364, 782), (342, 796), (306, 809)], DARK), ('poly', [(268, 797), (300, 783), (366, 770), (350, 784), (308, 799)], (138, 143, 150)),
          ('poly', [(248, 864), (288, 861), (290, 946), (262, 946), (250, 930)], DARK), *led, ('poly', [(343, 842), (353, 840), (345, 872), (331, 876)],
          (214, 118, 30))]
  size, k = (1900, 1267), 4
  sheet = smooth(drawing((size[0] * k, size[1] * k), 1, [(n, [(x * k, y * k) for x, y in p], c, *[w * k for w in more]) for n, p, c, *more in tail + head]),
    2.5)
  lit = drawing((size[0] * k, size[1] * k), 1, [('poly', [(x * k, y * k) for x, y in p], red) for p in (upper, lower)] + [('line', [(x * k, y * k) for x,
    y in p], (255, 255, 248), w * k) for _, p, _, w in led])
  lit = smooth(lit, 5.)
  return sheet, lit[..., :3] * lit[..., 3:]


def rear_sheet(picture):
  """The user's picture as the rear photograph would have it, its lamps off; and what they add."""
  a = np.asarray(picture.convert('RGBA')).astype(float) / 255.
  rgb, alpha = a[..., :3], a[..., 3]
  labels, _ = ndimage.label(alpha > .03)
  alpha = np.where(labels == labels[1000, 1000], alpha, 0.)
  red = np.clip(rgb[..., 0] - np.maximum(rgb[..., 1], rgb[..., 2]), 0., 1.)
  found, count = ndimage.label((red > .09) & (alpha > .5))
  sizes = ndimage.sum(np.ones_like(found), found, range(1, count + 1))
  lens = np.isin(found, 1 + np.argsort(sizes)[::-1][:2])
  lens = ndimage.gaussian_filter(ndimage.binary_dilation(ndimage.binary_fill_holes(lens), iterations=3).astype(float), 1.5)[..., None]
  t = np.clip((np.arange(2000.) - 675.) / 955., 0., 1.)
  light = FACE_LIGHT[0] + (FACE_LIGHT[1] - FACE_LIGHT[0]) * t
  shade = ((1. - light) / (1. - FACE_LIGHT[1]))[:, None, None]
  off = rgb * light[:, None, None] * (1. + (TINT - 1.) * shade) * (1. - lens) + rgb * LENS_OFF * lens
  glow = np.clip(rgb - off, 0., 1.) * lens * (red[..., None] > .05)
  stop = ndimage.gaussian_filter((red[690:712, 880:1120] > .10).astype(float), 1.)[..., None]
  glow[690:712, 880:1120] = np.maximum(glow[690:712, 880:1120], stop * np.array([1., .16, .13]))
  # beyond its outline the picture goes on as it is at the edge
  firm = ndimage.binary_erosion(alpha > .99, iterations=4)
  r, c = ndimage.distance_transform_edt(~firm, return_distances=False, return_indices=True)
  off, glow = off[r, c], glow[r, c]
  p = np.array(PICTURE, float)
  p = np.concatenate([p, np.stack([np.stack([3010 - p[:, 0, 0], p[:, 0, 1]], 1), np.stack([1932 - p[:, 1, 0], p[:, 1, 1]], 1)], 1)])
  p[:, 1] *= 2000 / 1932
  _, first = np.unique(p[:, 0], axis=0, return_index=True)
  way = RBFInterpolator(p[first, 0], p[first, 1], kernel='thin_plate_spline', smoothing=4.)
  k = 1.5
  x, y = np.meshgrid(np.arange(560 / k, 2450 / k), np.arange(360 / k, 1800 / k))
  coarse = way(np.stack([x[::12, ::12].ravel(), y[::12, ::12].ravel()], 1) * k).reshape(*x[::12, ::12].shape, 2)
  at = np.stack([ndimage.map_coordinates(coarse[..., i], [(y - y[0, 0]) / 12, (x - x[0, 0]) / 12], order=1, mode='nearest') for i in (1, 0)])
  sheets = [np.stack([ndimage.map_coordinates(s[..., i], at, order=1, mode='nearest') for i in range(3)], -1) for s in (off, glow)]
  # its names, black with a red rim
  im = Image.fromarray(np.uint8(np.clip(sheets[0], 0, 1) * 255))
  d = ImageDraw.Draw(im)
  for text, left, right, y0 in (('TRAVERSE', 858, 1066, 1243), ('AWD', 2070, 2146, 1250)):
    word = Image.new('L', (900, 160), 0)
    ImageDraw.Draw(word).text((20, 10), text, font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf', 110), fill=255)
    word = word.crop(word.getbbox()).resize((round((right - left) / k), round(27 / k)), Image.Resampling.LANCZOS)
    spot = round((left - 560) / k), round((y0 - 360) / k)
    ring = Image.fromarray(np.uint8(np.clip(ndimage.grey_dilation(np.asarray(word), size=(3, 3)), 0, 255)))
    d.bitmap(spot, ring, fill=(112, 34, 37))
    d.bitmap(spot, word, fill=(28, 28, 32))
  return np.asarray(im).astype(float) / 255., sheets[1], (560, 360, k)


def wheel_picture(size):
  """Its outer face: a black 20 inch wheel of six double spokes, two red stripes in one of the gaps."""
  c, tyre, rim = size / 2, size / 2, size / 2 * .262 / .394
  dot = lambda r, colour, x=c, y=c: ('dot', [(x - r, y - r), (x + r, y + r)], colour)
  at = lambda r, a: (c + r * np.cos(np.radians(a)), c + r * np.sin(np.radians(a)))
  shapes = [dot(tyre, (30, 31, 34)), dot(tyre * .93, (36, 37, 40)), dot(tyre * .90, (31, 32, 35)), dot(tyre * .76, (38, 39, 42)), dot(tyre * .745, (28, 29,
    32)), dot(rim, (74, 78, 85)), dot(rim * .965, (30, 32, 36)),
            dot(rim * .92, (9, 10, 11))]
  for lo, hi in ((.80, .855), (.875, .93)):
    shapes.append(('poly', [at(rim * r, a) for r, turn in ((hi, 1), (lo, -1)) for a in np.arange(45, 76)[::turn]], (212, 34, 32)))
  for k in range(6):
    a = 60 * k + 30
    for side in (-1, 1):
      by = lambda r, w: at(rim * np.hypot(r, w), a + side * np.degrees(np.arctan2(w, r)))
      shapes += [('line', [by(.28, .16), by(.94, .175)], (56, 59, 66), size * .040), ('line', [by(.40, .125), by(.93, .145)], (116, 121, 130), size * .008)]
    shapes.append(('line', [at(rim * .28, a), at(rim * .46, a)], (46, 49, 54), size * .07))
  shapes += [dot(rim * .36, (46, 49, 54)), dot(rim * .33, (38, 40, 45))]
  shapes += [dot(rim * .052, (170, 174, 180), *at(rim * .235, 60 * k)) for k in range(6)]
  shapes += [dot(rim * .135, (24, 25, 28)), bowtie(c, c, rim * .2, rim * .075, (150, 154, 160))]
  return np.asarray(drawing((size, size), 4, shapes).convert('RGB')).astype(float) / 255.


def tread_picture(w, h):
  shapes = [('poly', [(0, 0), (w, 0), (w, h), (0, h)], (33, 34, 37))]
  shapes += [('line', [(x, 0), (x + 5, h * .28)], (17, 18, 20), 2.5) for x in range(0, w, 11)] + [('line', [(x, h), (x + 5, h * .72)], (17, 18, 20),
    2.5) for x in range(5, w, 11)]
  shapes += [('line', [(0, h * y), (w, h * y)], (14, 15, 17), h * .06) for y in (.30, .50, .70)]
  return np.asarray(drawing((w, h), 4, shapes).convert('RGB')).astype(float) / 255.


def sample(sheet, x, y):
  return np.stack([ndimage.map_coordinates(sheet[..., i], [y, x], order=1, mode='nearest') for i in range(sheet.shape[-1])], -1)


def geometry(v, f):
  """(corners, triangles) without the old wheels and what nobody sees."""
  hub = np.stack([np.hypot(v[:, 0] - x, v[:, 2] - HUB_Z) for x in HUBS_WERE])
  old = ((hub.min(0) < .408) & (np.abs(v[:, 1]) > .66))[f].all(1)
  f = f[~old]
  back = v[f][..., 0].max(1) < 0
  gone = np.where(back, hidden(v, f, True), hidden(v, f, False))
  print('wheels', old.sum(), 'nobody sees', gone.sum(), 'of', len(f))
  f = f[~gone]
  return shaped(v, f), f


def main():
  head, v, uv, shine, f = read(OUT / 'ego_traverse_mesh.bin')
  new, f = geometry(v, f)
  n = normals(new, f)

  size = Image.open(OUT / 'ego_traverse_skin.jpg').size[0]
  skin = np.asarray(Image.open(OUT / 'ego_traverse_skin.jpg').convert('RGB')).astype(float) / 255.
  grey, much = skin.mean(2)[..., None], (soft(skin.min(2), .30, .55) * (np.ptp(skin, axis=2) < .12))[..., None]
  skin = np.clip(skin * (1. - much) + grey * PAINT[0] * PAINT[1] / PAINT[1].mean() * much, 0., 1.)
  glow, known, plain = np.zeros_like(skin), np.zeros((size, size), bool), np.zeros((size, size))
  front, front_lit = front_sheet()
  side, side_lit = side_sheet()
  rear, rear_lit, (rx, ry, rk) = rear_sheet(Image.open(sys.argv[1]))
  hubs = np.array([(x, HUB_Z) for x in HUBS])
  for t in f:
    x, y, share = inside(uv[t] * size - .5)
    on = (x >= 0) & (y >= 0) & (x < size) & (y < size)
    x, y, share = x[on], y[on], share[:, on]
    if not len(x):
      continue
    known[y, x] = True
    p, out = share.T @ new[t], share.T @ n[t]
    out /= np.maximum(np.linalg.norm(out, axis=1), 1e-9)[:, None]
    if (v[t] > FIN[0]).all() and (v[t] < FIN[1]).all() and v[t, 2].max() > 1.727:
      skin[y, x], plain[y, x] = np.array([.10, .11, .125]) + .08 * np.clip(out[:, 2:], 0., 1.), 1.
      continue
    house = np.hypot(p[:, :1] - hubs[:, 0], p[:, 2:] - hubs[:, 1]).min(1) < .478
    skin[y[house], x[house]] = .035
    if new[t, 0].min() > 1.75:                    # its face
      q, _ = FRONT(p)
      c = sample(front, q[:, 0], q[:, 1])
      much = soft(np.abs(out[:, 0]), .30, .50) * ~house       # also what is turned away, just under it
      a = (c[:, 3] * much)[:, None]
      skin[y, x] = skin[y, x] * (1. - a) + np.clip(c[:, :3] / NIGHT, 0., 1.) * a
      glow[y, x] = np.maximum(glow[y, x], sample(front_lit, q[:, 0], q[:, 1]) * much[:, None])
      plain[y, x] = np.maximum(plain[y, x], a[:, 0])
    if new[t, 0].max() < -1.75:                   # its back
      q, _ = REAR(p)
      u, w = (q[:, 0] - rx) / rk, (q[:, 1] - ry) / rk
      much = (soft(np.abs(out[:, 0]), .42, .60) * soft(-p[:, 0], 1.90, 2.05) * ~house)[:, None]
      skin[y, x] = skin[y, x] * (1. - much) + np.clip(sample(rear, u, w) / NIGHT, 0., 1.) * much
      glow[y, x] = np.maximum(glow[y, x], sample(rear_lit, u, w) * much)
      plain[y, x] = np.maximum(plain[y, x], much[:, 0])
    if new[t, 0].min() > 1.5 or new[t, 0].max() < -1.5:      # its lamps go around its corners
      q, _ = SIDE(p * (1, 0, 1) + np.abs(p) * (0, 1, 0))
      c = sample(side, q[:, 0] * 4, q[:, 1] * 4)
      # from behind the tail lamps end there and the car goes on
      ends = np.where(p[:, 0] < 0, np.maximum(1. - soft(np.abs(out[:, 0]), .42, .60), soft(np.abs(REAR(p)[0][:, 0] - 1505.), 785., 800.) * (p[:,
        0] > -2.45)), 1. - soft(np.abs(out[:, 0]), .30, .50))
      a = (c[:, 3] * ends * (np.abs(p[:, 1]) > .6) * (np.abs(out[:, 2]) < .85) * ~house)[:, None]
      skin[y, x] = skin[y, x] * (1. - a) + np.clip(c[:, :3] / NIGHT, 0., 1.) * a
      glow[y, x] = np.maximum(glow[y, x], sample(side_lit, q[:, 0] * 4, q[:, 1] * 4) * a)

  # the wheels and their treads have places that nothing uses
  taken, keep = ndimage.binary_dilation(known, iterations=3), known.copy()
  spots, quick = wheels_on(skin, taken, keep, wheel_picture(WHEEL_PX), tread_picture(WHEEL_PX, TREAD_PX))
  for picture in (skin, glow):
    around(picture, keep, 5)
  Image.fromarray(np.uint8(np.round(np.clip(skin, 0, 1) * 255))).save(OUT / 'ego_traverse_skin.jpg', quality=90, subsampling=0, optimize=True)
  Image.fromarray(np.uint8(np.round(np.clip(glow, 0, 1) * 255))).save(OUT / 'ego_traverse_glow.png', optimize=True)

  spot = np.clip((uv * size).astype(int), 0, size - 1)
  shine = np.where(plain[spot[:, 1], spot[:, 0]] > .5, .10, shine)
  steps = np.array([(a, b, 8 - a - b) for a in range(9) for b in range(9 - a)]) / 8
  at = np.clip((np.einsum('kc,tcd->tkd', steps, uv[f]) * size).astype(int), 0, size - 1)
  lit = glow.max(2)[at[..., 1], at[..., 0]].max(1) > .03
  x, y, z = new[f].mean(1).T
  tail = lit & (x < -1.4) & (z < 1.4)
  black = spots[1][:2] - 1.5 / size
  lv, ln, lf = liner(hubs, .72, .455, .17)
  body = {'v': np.concatenate([new, lv]), 'n': np.concatenate([n, ln]), 'uv': np.concatenate([uv, np.tile(black, (len(lv), 1))]),
    'shine': np.concatenate([shine, np.zeros(len(lv))])}
  parts = [{**body, 'name': 'body', 'f': np.concatenate([f, lf + len(new)])}]
  for name, mine in (('left', tail & (y > 0)), ('right', tail & (y < 0)), ('brake', lit & (x < -1.4) & (z > 1.4)), ('head', lit & (x > 1.4))):
    parts.append({**body, 'name': name, 'lamp': name, 'f': f[mine]})
  parts += wheel_parts(HUBS, .978, HUB_Z, .390, .262, .25, spots)
  listed = write(OUT / 'ego_traverse_mesh.bin', {**head, 'quick': quick, 'stamp': stamp(OUT / 'ego_traverse_skin.jpg', OUT / 'ego_traverse_glow.png')}, parts)
  print({p['name']: p['triangles'] for p in listed}, *((p.name, p.stat().st_size) for p in sorted(OUT.glob('ego_traverse_[msg]*'))))


if __name__ == '__main__':
  main()
