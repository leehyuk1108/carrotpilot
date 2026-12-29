#!/usr/bin/env python3
"""Makes our Traverse, a 2023 Redline, as a light 3D model: smooth surfaces through what was measured on photographs of the real one.

  python3 openpilot/selfdrive/carrot/web/tools/gen_ego_traverse.py
(needs numpy, scipy, Pillow and clang++; under a minute)

Where its lines run was read off photographs of it from the side, from behind, from ahead and from three corners (press photographs of a
2022 RS and a High Country, whose bodies are the same, and the maker's pictures of a Redline; none of them is in here). With the wheelbase,
the length, the height and the width of the car (3.073, 5.23, 1.78 and 2.00 m) the views are known to 1 to 2 cm. Its back is drawn as the
clusters have always shown it (ego_traverse.png).
"""
from pathlib import Path

import ego_shape
import numpy as np
from ego_kit import Camera, Skin, bowtie, bright, drawing, full, lens, mirrored, model, sample, smooth, soft, three, white
from ego_shape import ball, both, curve, either, gradient, inside_of, step
from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parent.parent / 'assets/pretty'
SIDE = Camera((.0585, 13.27, 1.446), -90, 0, 3802., 950, 633)           # 1900 px wide
REAR = Camera((-6.97, 0, 1.71), 0, 8.46, 4530., 1505, 1000)             # 3000 px wide
FRONT = Camera((7.47, 0, 1.43), 180, 4.44, 4760., 1497, 1000)
HUBS, HUB_Z, RADIUS, RIM = (1.595, -1.478), .39, .390, .262             # 255/55 R20
BOX = (-2.75, 0, .12), (2.8, 1.25, 1.9)

# --- its lines, metres ---------------------------------------------------------------------------------------------------
# seen from the side, down its middle: the bonnet (and, under the windows, what goes on from it), the windscreen and the roof
BONNET = curve([(-2.6, 1.34), (-1.6, 1.345), (-.8, 1.335), (0, 1.305), (.5, 1.275), (1.0, 1.25), (1.34, 1.218), (1.63, 1.176), (1.98, 1.126), (2.33, 1.044),
                (2.47, .992), (2.535, .945), (2.58, .885), (2.62, .80)], .03)
ROOF = curve([(-2.4, 1.655), (-2.2, 1.683), (-2.0, 1.704), (-1.5, 1.729), (-.8, 1.739), (-.1, 1.730), (.233, 1.708), (.47, 1.664), (.739, 1.566),
              (.931, 1.463), (1.339, 1.217), (1.5, 1.115)], .05)
# how far ahead its nose is at a height, how far back its tail; and how much less towards the sides
NOSE = curve([(.10, 2.40), (.18, 2.54), (.25, 2.615), (.44, 2.638), (.56, 2.628), (.70, 2.590), (.80, 2.566), (.88, 2.546), (.95, 2.520), (1.05, 2.46)], .012)
TAIL = curve([(.20, 2.30), (.28, 2.44), (.36, 2.54), (.444, 2.583), (.60, 2.587), (.645, 2.568), (.68, 2.536), (.80, 2.550), (.88, 2.555), (.96, 2.538),
              (1.04, 2.528), (1.16, 2.528), (1.215, 2.510), (1.27, 2.458), (1.31, 2.412), (1.45, 2.322), (1.6, 2.222), (1.72, 2.140)], .010)
NOSE_SIDE = curve([(0, 0), (.2, .006), (.4, .034), (.6, .098), (.75, .185), (.85, .28), (.95, .42)], .02)
TAIL_SIDE = curve([(0, 0), (.3, .012), (.6, .055), (.75, .108), (.85, .165), (.95, .25)], .02)
# half its width; the line along its shoulder; and how much less that is above that line and near the ground
WIDTH = curve([(-2.6, .76), (-2.45, .80), (-2.2, .872), (-1.9, .930), (-1.48, .968), (-1, .960), (0, .953), (1.0, .955), (1.6, .965), (1.9, .945),
               (2.2, .888), (2.4, .83), (2.64, .75)], .06)
SHOULDER = curve([(-2.4, 1.22), (-1.9, 1.215), (-1.14, 1.19), (-.02, 1.157), (1.1, 1.095), (1.85, 1.033), (2.3, .99)], .06)
ABOVE = curve([(-.6, .016), (-.40, .004), (-.20, .0), (-.02, .004), (0, .007), (.03, .019), (.07, .040), (.12, .066), (.2, .10), (.35, .17)], .006)
BELOW = curve([(.15, .12), (.22, .045), (.27, .012), (.34, .004), (.42, .006), (.475, .018), (.55, .013), (.72, 0), (2, 0)], .012)
# half the width of its cabin, 1.20 m and 1.64 m up
CABIN_LOW = curve([(-2.4, .765), (-2.0, .828), (-1.5, .868), (-.8, .892), (0, .896), (.5, .892), (1.0, .872), (1.5, .80)], .08)
CABIN_HIGH = curve([(-2.4, .575), (-2.0, .630), (-1.5, .678), (-.8, .705), (0, .715), (.5, .705), (1.0, .66), (1.5, .60)], .08)
# the wheel houses (front, rear), and the edge of the black lips around them: how far ahead, behind and above the hub
HOUSES = ((.448, .440, .488), (.440, .446, .518)), ((.495, .498, .540), (.486, .490, .579))
# in the front photograph: what lies deeper there
GRILLE = [(1490, 1462), (1200, 1452), (1075, 1440), (1036, 1428), (1000, 1370), (960, 1275), (922, 1176), (915, 1166), (982, 1092), (1020, 1097), (1200,
  1102),
          (1490, 1109)]
INTAKE = [(1490, 1704), (1130, 1692), (1094, 1656), (1104, 1636), (1490, 1640)]


def arch(x, z, sizes):
  return ego_shape.arch(x, z, HUBS, HUB_Z, sizes)


def lower(x, y, z, whole=True):
  """All below its windows; whole: with what is let into its back."""
  side = y - WIDTH(x) + ABOVE(z - SHOULDER(x)) + BELOW(z)
  up = z - BONNET(x + (.10 + .10 * step(x, 1.6, 2.4)) * y * y) + (.125 - .050 * step(x, 1.3, 2.0)) * y * y
  up = up - .016 * step(x, 1.15, 1.6) * (1. - step(y - .10 * (x - 1.3), .30, .44))      # its bonnet is higher in the middle
  car = both(side, up, .030 + .035 * step(x, .9, 1.5) - .02 * step(x, 2.0, 2.5))
  car = both(car, (x - NOSE(z) + NOSE_SIDE(y)) * .97, .07)
  hollow = whole * .034 * step(z, .80, .90) * (1. - step(z, 1.092, 1.112)) * (1. - step(y, .38 + .12 * (z - .8),
    .47 + .12 * (z - .8)))      # for its number plate
  car = both(car, -x - TAIL(z) + TAIL_SIDE(y) + hollow, .085)
  ground = np.interp(x, [-2.5, -1.9, -1., 1.2, 2.2], [.335, .275, .235, .235, .20]) + .25 * np.maximum(y - .8, 0.) * step(-x, 1.9, 2.1)
  return both(car, ground - z, .03), up


def glass_side(x, y, z):
  u = np.maximum((z - 1.2) / .44, 0.)
  return (y - CABIN_LOW(x) - (CABIN_HIGH(x) - CABIN_LOW(x)) * u - .072 * u * (1. - u)) * .90


def glass_up(x, y, z):
  up = z - ROOF(x + (.03 + .22 * step(x, .55, 1.25)) * y * y) + .05 * y * y
  return up / np.interp(x, [.2, .9], [1., 1.17])


def rail(x, y, z):
  middle = np.interp(x, [-1.95, -1.5, -.8, 0., .3], [.555, .598, .628, .632, .620])
  t = np.clip(np.minimum(x + 1.96, .16 - x) / .34, 0., 1.)
  up = ROOF(x) - .05 * middle**2 - .035 + .073 * (1. - (1. - t)**2.4)
  bar = np.hypot(np.maximum(np.abs(y - middle) - .007, 0.), np.maximum(z - up - .010, 0.)) - .013      # down to the roof: the slit under it is not seen
  bar = np.maximum(bar, 1.5 - z)
  return np.maximum(bar, np.maximum(-1.97 - x, x - .17))


def mirror(x, y, z):
  q = np.stack([x, y, z], 1)
  case = both(ball(q, (.862, 1.012, 1.252), (.080, .118, .076), .055), .55 * (z - 1.252) + (x - .862) - .075, .03)
  return either(case, ball(q, (.862, .92, 1.198), (.045, .08, .016), .014), .02)


def aerial(x, y, z):
  return ego_shape.fin(x, y, z, -1.815, 1.73)


def shape(p):
  """The whole car but for its wheels."""
  x, y, z = p[:, 0], np.abs(p[:, 1]), p[:, 2]
  car, _ = lower(x, y, z)
  ahead = np.flatnonzero((x > 2.) & (car < .1) & (car > -.1))      # what lies deeper in its face
  if len(ahead):
    q = FRONT(np.stack([x, -y, z], 1)[ahead])[0]
    for deep, edge in ((.022, full(GRILLE, 1497)), (.026, full(INTAKE, 1497))):
      car[ahead] += deep * step(-inside_of(edge, q), -4., 26.)
  over = glass_up(x, y, z)
  cabin = both(glass_side(x, y, z), over, .045)
  cabin = both(cabin, (-x - TAIL(z) + TAIL_SIDE(y)) * np.interp(z, [1.2, 1.3], [.97, .84]) + .08 * (1. - step(z, 1.18, 1.30)), .05)
  car = either(car, both(cabin, 1.07 - z, .01), .018)
  spoiler = both(both(over, -over - .034, .012), both(-x - 2.262 + .10 * y * y, y - .600 + .10 * step(-x, 2.0, 2.3), .03), .012)
  car = either(car, np.maximum(spoiler, x + 1.9), .012)
  car = np.where(z > .15, np.minimum(car, np.maximum(both(arch(x, z, HOUSES[1]), car - .010, .010), .78 - y)), car)
  car = both(car, -np.maximum(arch(x, z, HOUSES[0]), .60 - y), .008)
  car = either(np.minimum(car, mirror(x, y, z)), rail(x, y, z), .008)
  return np.minimum(car, aerial(x, y, z))


# --- what it looks like --------------------------------------------------------------------------------------------------
DARK, GLOSS, TRIM, LED, BUMPER = (24, 25, 28), (30, 32, 36), (48, 51, 56), (206, 210, 216), (40, 43, 47)
SEAM, GLASS = (84, 88, 96, 215), (34, 37, 42)


def front_sheet():
  """(what is drawn on its face in the front photograph's pixels, what its lamps add)"""
  m = 1497
  face = [
    # headlamp: a dark case, silver inside, a band of light along its outer and lower edge
    ('poly', [(735, 1003), (760, 1019), (812, 1040), (870, 1061), (930, 1080), (982, 1092), (958, 1118), (922, 1160), (915, 1170), (850, 1158), (760, 1138),
    (690, 1126), (696, 1098), (712, 1048), (727, 1010)], DARK),
    ('poly', [(730, 1012), (800, 1049), (880, 1077), (948, 1088), (902, 1136), (850, 1131), (780, 1118), (690, 1100), (704, 1056)], (138, 143, 150)),
    ('poly', [(720, 1036), (766, 1052), (822, 1072), (912, 1087), (884, 1117), (800, 1103), (704, 1083)], (92, 97, 104)),
    ('line', [(790, 1068), (850, 1086), (905, 1090)], (190, 195, 202), 4),
    # grille: all black, a bar with the badge, honeycomb above and below it
    ('poly', [(982, 1092), (1020, 1097), (1200, 1102), (m + 1, 1109), (m + 1, 1462), (1200, 1452), (1075, 1440), (1036, 1428), (1000, 1370), (960, 1275),
    (922, 1176), (915, 1166)], (15, 16, 19))]
  lamps = [('line', [(700, 1094), (752, 1101), (800, 1113), (892, 1129), (942, 1088)], LED, 13)]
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
  sheet = drawing(size, 1, mirrored(low + face + grille + bar + fog + lamps, m) + plate + badge)
  # the low beam is the lens in the bumper and the reflectors above it half lit, the high beam all of them
  inside, cells = face[1][1], [[(738, 1046), (790, 1066), (780, 1096), (722, 1078)], [(806, 1072), (858, 1088), (848, 1112), (796, 1100)], [(874, 1092), (918,
    1098), (890, 1121), (864, 1116)]]
  low_ = [('poly', inside, bright(.22)), *[('poly', p, bright(.55)) for p in cells], *lens([(718, 1332), (786, 1400)], .36)]
  high_ = [('poly', inside, bright(.2)), *[('poly', p, bright(1.)) for p in cells], *[(n, p, bright(.8), w) for n, p, _, w in fog[3:7]], *lens([(718, 1332), (786, 1400)], .36)]
  lit = three(size, 1.6, *(mirrored(one, m) for one in ([(k, p, bright(1.), w) for k, p, _, w in lamps], low_, high_)))
  return smooth(sheet, 1.6), lit, (0, 0, 1.)


def side_sheet():
  """What is on its left side, as the photograph has it, what its lamps add, its fuel door and its name."""
  window = [(638, 726), (645, 721), (655, 709), (680, 683), (712, 656), (750, 632), (800, 604), (850, 585), (900, 573), (950, 567), (990, 564), (1050, 563),
            (1150, 563), (1215, 564), (1232, 566), (1245, 576), (1270, 609), (1290, 639), (1294, 648), (1290, 655), (1255, 674), (1225, 690), (1205, 694),
            (1100, 700), (985, 705), (800, 714), (700, 720)]
  panes = [[(714, 664), (750, 641), (800, 612), (850, 593), (900, 581), (950, 575), (970, 574), (950, 700), (800, 708), (742, 712), (736, 700), (716, 690)],
           [(1014, 572), (1184, 571), (1187, 690), (1017, 697)],
           [(1197, 572), (1217, 573), (1225, 578), (1264, 640), (1266, 650), (1261, 656), (1224, 681), (1205, 688), (1198, 689)]]
  back = [(1324, 574), (1330, 569), (1552, 571), (1660, 573), (1690, 610), (1725, 676), (1458, 675), (1446, 673), (1437, 667), (1330, 582)]
  glass = [('poly', window, DARK), ('poly', back, DARK), *[('poly', p, GLASS) for p in panes],
           ('poly', [(1332, 573), (1548, 575), (1634, 671), (1458, 671), (1448, 669), (1440, 663)], GLASS),
           ('poly', [(1185, 570), (1194, 570), (1197, 691), (1189, 691)], (92, 91, 90)), ('line', [(992, 566), (984, 704)], (10, 11, 13), 1.6),
           ('line', [(1553, 571), (1641, 675)], (82, 84, 88), 1.2), ('line', [(1437, 667), (1330, 582), (1324, 574)], (70, 73, 78), 1.)]
  seams = [('line', p, SEAM, 1.3) for p in (
    [(638, 727), (631, 742), (629, 780), (630, 840), (633, 880), (640, 936)], [(984, 705), (982, 712), (975, 722), (971, 780), (969, 900), (973, 915)],
    [(1294, 652), (1306, 668), (1313, 680), (1318, 700), (1322, 725), (1326, 770), (1328, 800)], [(1636, 752), (1530, 802)], [(314, 809), (350, 824), (372,
    824)])]
  black = (24, 25, 27)
  seams += [('line', p, black, 1.4) for p in ([(640, 936), (643, 955), (650, 968), (660, 975), (676, 977)], [(973, 915), (978, 965), (982, 970)],
                                              [(1240, 964), (1258, 961), (1268, 950), (1275, 918)])]
  sill = [('poly', [(600, 939), (660, 938), (690, 930), (720, 926), (800, 921), (970, 914), (1100, 909), (1135, 908), (1170, 912), (1220, 917), (1310, 916),
                    (1310, 1080), (600, 1080)], (44, 46, 51)),
          ('poly', [(660, 939), (690, 930), (720, 926), (800, 921), (971, 914), (1135, 909), (1170, 912), (1220, 918), (1135, 922), (971, 929), (700, 939)],
          (27, 28, 32)),
          ('line', [(664, 937), (690, 930), (720, 926), (800, 921), (971, 914), (1135, 909), (1170, 912), (1216, 917)], (96, 100, 108), 1.),
          ('line', [(676, 978), (980, 970), (1240, 965)], (74, 77, 83), 1.1)]
  bumpers = [('poly', [(1530, 901), (1578, 899), (1600, 898), (1615, 895), (1640, 884), (1675, 863), (1692, 857), (1800, 857), (1800, 1080), (1530, 1080)],
    BUMPER),
             ('poly', [(150, 905), (205, 905), (211, 915), (225, 942), (270, 948), (286, 950), (292, 954), (360, 954), (360, 1080), (150, 1080)], GLOSS)]
  handles = []
  for x0, y0, x1, y1 in ((880, 741, 954, 754), (1230, 726.5, 1304, 739.5)):
    m, h = (x0 + x1) / 2 - 6, (y0 + y1) / 2
    handles += [('dot', [(m - 16, h - 13.5), (m + 16, h + 13.5)], (128, 132, 140)), ('dot', [(m - 14, h - 9), (m + 14, h + 13)], (150, 155, 163)),
                ('round', [(x0, y0), (x1, y1)], (22, 23, 26), 6), ('line', [(x0 + 6, y0 + 2.6), (x1 - 6, y0 + 2.2)], (116, 121, 129), 1.6)]
  red, off = (255, 46, 40), (56, 14, 17)
  upper = [(1580, 706), (1660, 706), (1684, 710), (1720, 711), (1720, 726), (1690, 724), (1668, 721), (1655, 719), (1645, 714), (1588, 713)]
  below = [(1636, 745), (1650, 731), (1660, 728), (1684, 732), (1720, 733), (1720, 743), (1690, 743), (1660, 745)]
  tail = [('poly', [(1548, 706), (1556, 701), (1620, 700), (1662, 699), (1688, 698), (1720, 698), (1720, 747), (1680, 746), (1650, 749), (1636, 752), (1622,
    742),
                    (1605, 732), (1565, 719), (1553, 712)], (30, 18, 21)),
          ('poly', upper, off), ('poly', below, off), ('poly', [(1603, 720), (1622, 720), (1638, 729), (1644, 735), (1630, 732)], (62, 15, 18))]
  led = [('line', [(250, 802), (300, 800), (340, 787), (368, 770)], LED, 4), ('line', [(284, 868), (283, 940)], LED, 5)]
  head = [('poly', [(215, 806), (238, 789), (262, 779), (300, 770.5), (340, 766.5), (378, 764.5), (377, 772), (364, 782), (342, 796), (314, 809), (306,
    809)], DARK),
          ('poly', [(250, 794), (300, 778), (362, 769), (338, 784), (300, 795)], (138, 143, 150)),
          ('poly', [(249, 785), (282, 779.5), (346, 770.5), (332, 782), (300, 791.5), (246, 794)], (92, 97, 104)),
          ('poly', [(236, 870), (262, 861), (286, 863), (290, 870), (287, 946), (262, 946), (240, 936)], DARK), ('poly', [(215, 940), (270, 933), (288,
          933), (287, 949), (215, 947)], (186, 190, 197)), *led,
          ('poly', [(342, 842), (353, 840), (345, 858), (335, 874), (327, 873), (333, 858)], (214, 118, 30))]
  size, k = (1900, 1267), 3
  at = lambda shapes: [(n, [(x * k, y * k) for x, y in p], c, *[w * k for w in more]) for n, p, c, *more in shapes]
  sheet = drawing((size[0] * k, size[1] * k), 1, at(seams[:5] + sill + bumpers + seams[5:] + glass + handles + tail + head))
  sheet = smooth(sheet, 1.5)
  word = Image.new('L', (900, 160), 0)
  ImageDraw.Draw(word).text((20, 10), 'TRAVERSE', font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf', 110), fill=255)
  word = np.asarray(word.crop(word.getbbox()).resize((143 * k, 11 * k), Image.Resampling.LANCZOS)).astype(float) / 255.
  lit = smooth(drawing((size[0] * k, size[1] * k), 1, at([('poly', p, red) for p in (upper, below)])), 4.)
  inside = head[1][1]
  # the reflectors of front_sheet() go on around the corner: the first is its outermost
  cells = [[(292, 778), (271, 782), (264, 792), (290, 789)], [(299, 779), (346, 770.5), (332, 782), (298, 789)]]
  front = three((size[0] * k, size[1] * k), 4., at([(n, p, bright(1.), w) for n, p, _, w in led]), at([('poly', inside, bright(.22))] + [('poly', p, bright(
    .55)) for p in cells]), at([('poly', inside, bright(.2))] + [('poly', p, bright(1.)) for p in cells]))
  fuel = smooth(drawing((size[0] * k, size[1] * k), 1, at([('round', [(1444.5, 715.5), (1502.5, 757.5)], SEAM, 15), ('round', [(1445.8, 716.8), (1501.2,
    756.2)], (0, 0, 0, 0), 14)])), 1.5)
  return sheet, lit[..., :3] * lit[..., 3:] + front, (0, 0, 1. / k), fuel, np.pad(word, 3)[..., None]


def rear_sheet():
  """(what is on its back in the rear photograph's pixels, its lamps off; what they add)"""
  m, k, (x0, y0), (w, h) = 1505, .8, (600, 300), (1810, 1500)
  glass = [('poly', [(740, 706), (782, 714), (1000, 731), (985, 330), (930, 355), (820, 560)], (21, 23, 26)),
           ('poly', [(782, 714), (872, 560), (958, 372), (985, 330), (m, 325), (m, 741), (1250, 737), (1000, 731)], (21, 23, 26)),
           ('poly', [(797, 706), (884, 556), (962, 392), (985, 392), (925, 556), (842, 709)], (52, 57, 63)),
           ('poly', [(858, 707), (932, 560), (968, 452), (1000, 440), (1250, 446), (m, 448), (m, 733), (1250, 729), (1000, 722)], (34, 38, 42))]
  case = [(1135, 837), (1000, 819), (890, 807), (800, 801), (735, 799), (690, 796), (670, 860), (680, 946), (706, 951), (950, 960), (975, 951), (1030, 907),
    (1080, 902)]
  bars = [[(690, 832), (728, 836), (762, 865), (819, 857), (819, 885), (737, 890), (690, 884)],
          [(831, 855), (890, 849), (960, 854), (995, 842), (1095, 851), (1057, 886), (1000, 885), (890, 876), (831, 882)],
          [(690, 906), (725, 905), (819, 896), (819, 912), (757, 917), (737, 936), (690, 938)],
          [(831, 895), (900, 891), (1000, 900), (952, 938), (860, 935), (880, 914), (831, 914)]]
  lamp = [('poly', case, (30, 13, 16)), *[('poly', p, (56, 14, 17)) for p in bars],
          ('poly', [(762, 868), (819, 860), (819, 866), (764, 873)], (84, 22, 25)), ('poly', [(831, 857), (890, 852), (960, 857), (995, 846), (1088, 853),
          (1084, 858), (960, 863), (831, 863)], (84, 22, 25))]
  bar = [('poly', [(1080, 902), (1135, 837), (m, 833), (m, 906)], (28, 31, 34)), ('poly', [(1112, 864), (1135, 838), (m, 834), (m, 866)], (58, 62, 67)),
         ('poly', [(1080, 902), (1112, 865), (1168, 852), (1190, 872), (1160, 904)], (36, 39, 43)), ('line', [(1135, 837), (m, 833)], (92, 97, 103), 2.5)]
  shut = [('line', [(825, 802), (821, 960), (806, 1120), (803, 1210), (806, 1300), (822, 1326), (852, 1338), (1165, 1353), (m, 1354)], (78, 83, 91), 3.)]
  bumper = [('poly', [(560, 1338), (690, 1338), (742, 1295), (806, 1293), (822, 1326), (852, 1339), (1165, 1355), (m, 1356), (m, 1900), (560, 1900)], (27,
    29, 32)),
            ('poly', [(748, 1303), (802, 1302), (820, 1333), (852, 1346), (1165, 1362), (1366, 1363), (1392, 1404), (1165, 1418), (900, 1416), (800, 1402)],
            (48, 52, 57)),
            ('line', [(690, 1412), (800, 1405), (900, 1420), (1165, 1423), (1396, 1409), (m, 1411)], (84, 89, 95), 3.),
            ('poly', [(1366, 1359), (m, 1360), (m, 1404), (1400, 1402)], (13, 14, 16)), ('line', [(1366, 1360), (1398, 1404), (m, 1406)], (58, 62, 67), 3.),
            ('poly', [(1275, 1500), (m, 1500), (m, 1900), (1275, 1900)], (22, 24, 27)), ('line', [(700, 1530), (860, 1560), (905, 1640), (1140, 1650),
            (1275, 1610)], (44, 48, 52), 4.),
            ('poly', [(926, 1484), (936, 1480), (1090, 1490), (1104, 1504), (1100, 1511), (930, 1499)], (112, 23, 25)),
            ('poly', [(900, 1555), (930, 1535), (1110, 1538), (1136, 1562), (1140, 1625), (896, 1622)], (12, 13, 14)),
            ('poly', [(912, 1562), (934, 1546), (1104, 1549), (1124, 1564), (1130, 1617), (906, 1614)], (132, 138, 146)), ('poly', [(924, 1569), (940,
            1557), (1098, 1560), (1112, 1571),
                                                                                                                (1117, 1607), (918, 1604)], (15, 16, 18))]
  wiper = [('poly', [(1168, 662), (1184, 651), (1300, 648), (1480, 661), (1534, 676), (1541, 694), (1520, 706), (1478, 704), (1440, 690), (1300, 679),
    (1180, 676)], (15, 16, 18)),
           ('line', [(1186, 656), (1300, 653), (1480, 666), (1528, 679)], (56, 60, 65), 3.)]
  plate = [('round', [(1317, 930), (1690, 1077)], (150, 155, 163), 14), ('round', [(1320, 932), (1687, 1074)], (201, 205, 212), 12)]
  badge = [bowtie(m, 871, 266, 78, (166, 173, 182)), bowtie(m, 871, 240, 56, (24, 26, 29))]
  stop = [('poly', [(1355, 363), (1655, 363), (1650, 387), (1360, 387)], (56, 14, 17))]
  at = lambda shapes: [(n, [((x - x0) * k, (y - y0) * k) for x, y in p], c, *[t * k for t in more]) for n, p, c, *more in shapes]
  size = round(w * k), round(h * k)
  sheet = drawing(size, 2, at(mirrored(shut + bumper + glass + bar + lamp + [('line', [(825, 802), (823, 958)], (12, 8, 9), 4.)],
    m) + stop + wiper + plate + badge))
  for text, left, right, top in (('TRAVERSE', 858, 1066, 1243), ('AWD', 2070, 2146, 1250)):      # its names, black with a red rim
    word = Image.new('L', (900, 160), 0)
    ImageDraw.Draw(word).text((20, 10), text, font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf', 110), fill=255)
    word = word.crop(word.getbbox()).resize((round((right - left) * k), round(27 * k)), Image.Resampling.LANCZOS)
    spot = round((left - x0) * k), round((top - y0) * k)
    d = ImageDraw.Draw(sheet)
    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
      d.bitmap((spot[0] + dx, spot[1] + dy), word, fill=(112, 34, 37, 255))
    d.bitmap(spot, word, fill=(28, 28, 32, 255))
  lit = smooth(drawing(size, 2, at(mirrored([('poly', p, (255, 46, 40)) for p in bars], m) + [(*stop[0][:2], (255, 46, 40))])), 1.5)
  around = smooth(drawing(size, 2, at(mirrored([('poly', case, (255, 40, 36))], m))), 2.)
  return smooth(sheet, .9), np.maximum(lit[..., :3] * lit[..., 3:], .16 * around[..., :3] * around[..., 3:]), (x0, y0, 1. / k)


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
      by = lambda r, w, a=a, side=side: at(rim * np.hypot(r, w), a + side * np.degrees(np.arctan2(w, r)))
      shapes += [('line', [by(.28, .16), by(.94, .175)], (56, 59, 66), size * .040), ('line', [by(.40, .125), by(.93, .145)], (116, 121, 130), size * .008)]
    shapes.append(('line', [at(rim * .28, a), at(rim * .46, a)], (46, 49, 54), size * .07))
  shapes += [dot(rim * .36, (46, 49, 54)), dot(rim * .33, (38, 40, 45))]
  shapes += [dot(rim * .052, (170, 174, 180), *at(rim * .235, 60 * k)) for k in range(6)]
  shapes += [dot(rim * .135, (24, 25, 28)), bowtie(c, c, rim * .2, rim * .075, (150, 154, 160))]
  return np.asarray(drawing((size, size), 4, shapes).convert('RGB')).astype(float) / 255.


def paint(p, n, sky):
  """The colours of its places p, facing n, with so much sky over them; what its lamps add there; and how it shines."""
  x, y, z = p.T
  wide, beside, flat = np.abs(y), np.abs(n[:, 1]), np.stack([x, np.abs(y), z], 1)
  own = white(n, sky)
  skin = Skin(own.copy(), sky)
  house, lip = arch(x, z, HOUSES[0]), arch(x, z, HOUSES[1])
  near = np.minimum(np.abs(x - HUBS[0]), np.abs(x - HUBS[1])) < .56

  # its glass above
  top, side = glass_up(x, wide, z), glass_side(x, wide, z)
  screen = (x > .3) & (np.abs(top) < .012) & (lower(x, wide, z)[1] > .012)
  skin.lay(np.array(DARK) / 255., screen * soft(x, .505, .515) * soft(-side, .050, .058), .16)
  skin.lay(np.array(GLASS) / 255., screen * soft(x, .545, .555) * soft(-side, .095, .105) * soft(z, 1.245, 1.255), .16)
  for ahead, behind in ((.36, -.46), (-.72, -1.42)):      # and in its roof
    edge = np.minimum(np.minimum(ahead - x, x - behind), .53 - wide)
    skin.lay(np.array((27, 29, 33)) / 255., (np.abs(top) < .012) * soft(edge, -.004, .004), .16)
  for d, line in ((wide - np.interp(x, [1.15, 1.6, 2.0, 2.3], [.80, .80, .765, .68]), (x > 1.2) & (x < 2.28) & (n[:, 2] > .5)),
                  (x + 2.02, (np.abs(top) < .012) & (wide < .60))):      # the edges of its bonnet and of its tailgate
    skin.lay(np.array(SEAM[:3]) / 255., line * .8 * (1. - soft(np.abs(d), .0015, .0045)))

  # its sides, its face and its back: they take turns where the car itself turns, whatever is let into it
  end = np.abs(x) > 1.7
  turned = n.copy()
  turned[end] = gradient(lambda p: lower(p[:, 0], np.abs(p[:, 1]), p[:, 2], False)[0], p[end], .004)
  turned /= np.maximum(np.linalg.norm(turned, axis=1), 1e-9)[:, None]
  low = z < 1.16
  turned = np.where((x < 0)[:, None] & ~low[:, None], n, turned)
  face, back = soft(turned[:, 0], .36, .46) * (x > 1.75), soft(-turned[:, 0], .44, .58) * soft(-x, 1.90, 2.05)
  round_ = np.maximum(1. - back, soft(np.abs(REAR(p)[0][:, 0] - 1505.), 785., 800.) * (x > -2.45) * (z > .9))      # its tail lamps go around the corner
  sheet, _, (_, _, k), fuel, name = SHEETS['side']
  k = 1. / k
  q = SIDE(flat)[0]
  c = sample(sheet, q[:, 0] * k, q[:, 1] * k)
  beside = np.maximum(beside, np.abs(turned[:, 1]))
  much = np.where(x < 0, round_, 1. - face) * (wide > .55) * soft(beside, .20, .34)
  glass = (q[:, 1] < 727) & (c[:, :3].max(1) < .2) & (z > 1.15) & (x > -2.3) & ~((q[:, 0] > 1548) & (q[:, 1] > 700))
  skin.pictures(p, ((lambda p: SIDE(p * (1, 0, 1) + np.abs(p) * (0, 1, 0)), SHEETS['side'][:3], much), (FRONT, SHEETS['front'], face * (x > 1.9)),
                    (REAR, SHEETS['rear'], (1. - round_) * (x < -1.75) * (z < 1.72))), np.where(glass | (x < -1.9) & (z > 1.31), .16, .12))
  c = sample(fuel, q[:, 0] * k, q[:, 1] * k)
  skin.lay(c[:, :3], c[:, 3] * (y > .5) * soft(beside, .4, .6))
  along = np.where(y > 0, q[:, 0] - 648, 791 - q[:, 0])
  c = sample(name, along * k + 3, (q[:, 1] - 807.5 + (q[:, 0] - 648) * .045) * k + 3)[:, 0]
  skin.lay(np.array((62, 20, 23)) / 255., c * (wide > .9) * (x > 0))
  # the lips of its wheel houses
  skin.lay(np.array(TRIM) / 255. * (.80 + .45 * soft(n[:, 2:], -.2, .7)), near * (wide > .78) * (1. - soft(lip, .003, .009)) * (z > .22))

  # what stands out: its rails, its mirrors and its aerial
  black = (np.array([.085, .09, .10]) + .13 * soft(n[:, 2:], .1, 1.)) * (.6 + .4 * sky[:, None])
  skin.lay(black, 1. * (rail(x, wide, z) < .009), .3)
  seen = mirror(x, wide, z) < .004
  skin.lay(black, 1. * seen, .5)
  skin.lay(np.array((150, 156, 165)) / 255., seen * soft(-n[:, 0], .80, .90) * (z > 1.19), .3)
  skin.lay(np.array((196, 30, 30)) / 255., seen * (x > .862) * (1. - soft(np.abs(z - 1.268), .004, .007)) * (wide > .93), .3)
  skin.lay(own, 1. * (aerial(x, wide, z) < .003), .42, False)
  # what nobody shall see
  dark = near * (wide < WIDTH(x) + .02) * np.maximum(1. - soft(house, .003, .008), 0.) * (wide > .55) * (z < 1.) + (n[:, 2] < -.6) * (z < .42)
  skin.lay(np.full(3, .035), np.clip(dark, 0., 1.), 0.)
  return skin


SHEETS = {}


def main():
  SHEETS.update(side=side_sheet(), front=front_sheet(), rear=rear_sheet())
  model(OUT, 'traverse', shape, BOX, paint, {'length': 5.23, 'width': 2., 'height': 1.8}, (HUBS, .972, HUB_Z, RADIUS, RIM, .25), wheel_picture,
        lambda x, y, z: {'left': (x < -1.4) & (z < 1.4) & (y > 0), 'right': (x < -1.4) & (z < 1.4) & (y < 0), 'brake': (x < -1.4) & (z > 1.4),
          'head': x > 1.4})


if __name__ == '__main__':
  main()
