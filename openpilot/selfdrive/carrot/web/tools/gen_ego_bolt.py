#!/usr/bin/env python3
"""Makes the Bolt EUV as a light 3D model: smooth surfaces through what was measured on photographs of the real one.

  python3 openpilot/selfdrive/carrot/web/tools/gen_ego_bolt.py
(needs numpy, scipy, Pillow and clang++; under a minute)

Points of the car were read off a press photograph of its side and photographs of its back and its face; none of them is in here. With the
wheelbase, the length, the width and the height of the car (2.675, 4.306, 1.77 and 1.616 m) the views are known to 1 to 2 cm. Its back is
drawn as the clusters have always shown it (ego_bolt.png), and its lamps light up as they do there (ego_bolt_lamp.png).
"""
from pathlib import Path

import ego_shape
import numpy as np
from ego_kit import Camera, Skin, bowtie, bright, drawing, full, lens, mirrored, model, sample, smooth, soft, three, white
from ego_shape import ball, both, curve, either, gradient, inside_of, step
from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parent.parent / 'assets/pretty'
SIDE = Camera((-.033, 14.3, .896), -90, 0, 3800., 750, 500)             # 1500 px wide, as the others
REAR = Camera((-8.878, 0, .957), 0, 1.012, 4190., 752, 562.5)
FRONT = Camera((6.003, 0, .829), 180, 1.011, 2592., 745, 562.5)
HUBS, HUB_Z, RADIUS, RIM = (1.286, -1.387), .320, .323, .232            # 215/50 R17
WHEEL_Y = .863
BOX = (-2.3, 0, .10), (2.3, 1.1, 1.75)

# --- its lines, metres ---------------------------------------------------------------------------------------------------
# seen from the side, down its middle: the bonnet (and, under the windows, what goes on from it), the windscreen and the roof
BONNET = curve([(-2.2, 1.21), (-1.4, 1.235), (-.6, 1.225), (0, 1.205), (.5, 1.185), (.9, 1.165), (1.141, 1.143), (1.284, 1.118), (1.50, 1.086), (1.66, 1.055),
                (1.80, 1.020), (1.90, .986), (1.99, .945), (2.05, .905), (2.10, .85), (2.15, .76)], .03)
ROOF = curve([(-2.3, 1.38), (-2.0, 1.452), (-1.77, 1.500), (-1.576, 1.532), (-1.3, 1.565), (-.8, 1.593), (-.3, 1.602), (0, 1.594), (.193, 1.568),
              (.34, 1.527), (.531, 1.449), (.72, 1.355), (.908, 1.245), (1.141, 1.10), (1.4, .93)], .05)
# how far ahead its nose is at a height, how far back its tail; and how much less towards the sides
NOSE = curve([(.10, 1.80), (.177, 1.94), (.245, 2.080), (.309, 2.122), (.42, 2.128), (.557, 2.124), (.64, 2.140), (.70, 2.150), (.77, 2.140), (.851, 2.108),
              (.91, 2.070), (1.0, 1.98)], .012)
TAIL = curve([(.15, 1.72), (.256, 1.93), (.298, 2.045), (.36, 2.125), (.475, 2.152), (.587, 2.148), (.64, 2.138), (.70, 2.108), (.745, 2.096), (.896, 2.064),
              (1.0, 2.056), (1.10, 2.050), (1.16, 2.030), (1.20, 1.995), (1.31, 1.865), (1.45, 1.722), (1.6, 1.57)], .010)
NOSE_SIDE = curve([(0, 0), (.2, .014), (.44, .085), (.53, .145), (.60, .200), (.72, .295), (.80, .39), (.88, .52)], .02)
TAIL_SIDE = curve([(0, 0), (.3, .008), (.5, .030), (.65, .068), (.75, .125), (.82, .195), (.90, .32)], .02)
# half its width; the line along its shoulder; and how much less that is above that line and near the ground
WIDTH = curve([(-2.2, .72), (-2.05, .775), (-1.85, .832), (-1.6, .870), (-1.387, .884), (-1.1, .880), (-.6, .870), (0, .868), (.6, .872), (1.0, .880),
               (1.286, .885), (1.5, .872), (1.7, .826), (1.9, .742), (2.0, .690), (2.16, .58)], .06)
SHOULDER = curve([(-2.1, 1.085), (-1.6, 1.060), (-1.0, 1.028), (0, .985), (1.0, .945), (1.6, .905), (2.0, .87)], .06)
ABOVE = curve([(-.6, .010), (-.40, .003), (-.20, .0), (-.02, .004), (0, .007), (.03, .018), (.07, .038), (.12, .064), (.2, .10), (.35, .17)], .006)
BELOW = curve([(.13, .13), (.20, .045), (.25, .012), (.32, .003), (.39, .010), (.46, .022), (.56, .016), (.70, .002), (.78, 0), (2, 0)], .012)
# half the width of its cabin, 1.11 m and 1.50 m up
CABIN_LOW = curve([(-2.1, .66), (-1.9, .725), (-1.4, .792), (-.8, .812), (0, .812), (.5, .795), (.9, .745), (1.3, .66)], .08)
CABIN_HIGH = curve([(-2.1, .46), (-1.75, .525), (-1.4, .568), (-.8, .600), (0, .608), (.4, .598), (.9, .55), (1.3, .50)], .08)
# the wheel houses (front, rear), and the edge of the black lips around them: how far ahead, behind and above the hub
HOUSES = ((.372, .372, .389), (.372, .372, .389)), ((.452, .452, .468), (.452, .452, .468))
# in the front photograph: what lies deeper there
GRILLE = [(740, 862), (600, 857), (444, 836), (435, 829), (392, 740), (400, 702), (444, 627), (472, 607), (740, 610)]
INTAKE = [(740, 846), (553, 838), (446, 826), (424, 770), (540, 770), (740, 768)]


def arch(x, z, sizes):
  return ego_shape.arch(x, z, HUBS, HUB_Z, sizes, 2.1)


def lower(x, y, z, whole=True):
  """All below its windows; whole: with what is let into its back."""
  side = y - WIDTH(x) + ABOVE(z - SHOULDER(x)) + BELOW(z)
  up = z - BONNET(x + (.10 + .12 * step(x, 1.4, 2.0)) * y * y) + (.125 - .040 * step(x, 1.1, 1.8)) * y * y
  up = up - .010 * step(x, .95, 1.4) * (1. - step(y - .10 * (x - 1.1), .34, .48))      # its bonnet is higher in the middle
  car = both(side, up, .030 + .030 * step(x, .8, 1.4) - .02 * step(x, 1.7, 2.1))
  corner = NOSE_SIDE(y) + .10 * step(y, .34, .72) * step(z, .52, .80)      # its corners are swept back more where its lamps are
  car = both(car, (x - NOSE(z) + corner) * .97, .06)
  hollow = whole * .026 * step(z, .795, .87) * (1. - step(z, 1.015, 1.032)) * (1. - step(y, .31 + .62 * (z - .83),
    .36 + .62 * (z - .83)))      # for its number plate
  car = both(car, -x - TAIL(z) + TAIL_SIDE(y) + hollow, .07)
  ground = np.interp(x, [-2.2, -1.8, -1., 1., 1.7, 2.1], [.31, .27, .215, .215, .20, .24])
  return both(car, ground - z, .03), up


def glass_side(x, y, z):
  u = np.maximum((z - 1.11) / .39, 0.)
  return (y - CABIN_LOW(x) - (CABIN_HIGH(x) - CABIN_LOW(x)) * u - .055 * u * (1. - u)) * .90


def glass_up(x, y, z):
  up = z - ROOF(x + (.03 + .30 * step(x, .35, 1.0)) * y * y) + .060 * y * y
  return up / np.interp(x, [.1, .7], [1., 1.17])


def rail(x, y, z):
  middle = np.interp(x, [-1.5, -1.1, -.6, 0., .2], [.468, .492, .508, .510, .500])
  t = np.clip(np.minimum(x + 1.52, .19 - x) / .26, 0., 1.)
  up = ROOF(x) - .06 * middle**2 - .035 + .056 * (1. - (1. - t)**2.4)
  bar = np.hypot(np.maximum(np.abs(y - middle) - .006, 0.), np.maximum(z - up - .008, 0.)) - .012      # down to the roof: the slit under it is not seen
  bar = np.maximum(bar, 1.38 - z)
  return np.maximum(bar, np.maximum(-1.53 - x, x - .20))


def mirror(x, y, z):
  q = np.stack([x, y, z], 1)
  case = both(ball(q, (.605, .922, 1.135), (.070, .100, .070), .050), .55 * (z - 1.135) + (x - .605) - .066, .03)
  return either(case, ball(q, (.600, .82, 1.082), (.035, .07, .014), .012), .02)


def aerial(x, y, z):
  return ego_shape.fin(x, y, z, -1.36, 1.560)


def shape(p):
  """The whole car but for its wheels."""
  x, y, z = p[:, 0], np.abs(p[:, 1]), p[:, 2]
  car, _ = lower(x, y, z)
  ahead = np.flatnonzero((x > 1.7) & (car < .1) & (car > -.1))      # what lies deeper in its face
  if len(ahead):
    q = FRONT(np.stack([x, -y, z], 1)[ahead])[0]
    for deep, edge in ((.012, full(GRILLE, 745)), (.016, full(INTAKE, 745))):
      car[ahead] += deep * step(-inside_of(edge, q), -2., 13.)
  over = glass_up(x, y, z)
  cabin = both(glass_side(x, y, z), over, .045)
  cabin = both(cabin, (-x - TAIL(z) + TAIL_SIDE(y)) * np.interp(z, [1.12, 1.25], [.97, .70]) + .07 * (1. - step(z, 1.08, 1.20)), .05)
  car = either(car, both(cabin, .96 - z, .01), .018)
  spoiler = both(both(over, -over - .030, .010), both(-x - 1.772 + .10 * y * y, y - .545 + .07 * step(-x, 1.45, 1.80), .05), .010)
  car = either(car, np.maximum(spoiler, x + 1.42), .012)
  car = np.where(z > .13, np.minimum(car, np.maximum(both(arch(x, z, HOUSES[1]), car - .009, .009), .70 - y)), car)
  car = both(car, -np.maximum(arch(x, z, HOUSES[0]), .54 - y), .008)
  car = either(np.minimum(car, mirror(x, y, z)), rail(x, y, z), .008)
  return np.minimum(car, aerial(x, y, z))


# --- what it looks like --------------------------------------------------------------------------------------------------
BLACK, CLAD, GLASS, LED, CHROME = (21, 22, 25), (37, 39, 43), (33, 36, 41), (206, 210, 216), (176, 180, 187)
SEAM = (92, 96, 104, 190)
WINDOWS = [(478, 456), (494, 434), (550, 390.5), (600, 366.5), (650, 344.5), (700, 331), (750, 325), (801, 323), (950, 326), (1012, 334), (1071, 340.5),
  (1143, 349.5), (1206, 336),
           (1213, 338), (1212, 347), (1192, 357), (1278, 420), (1290, 426), (1214, 423), (1156, 376), (1145, 371), (1127, 373.5), (1087, 385), (1045, 398),
           (1000, 414.5), (963, 426), (930, 433), (801, 439.5), (700, 446), (581, 454.5), (501, 460.5), (484, 460.5)]
PANES = [[(556, 397), (600, 373), (650, 351), (700, 337), (750, 331), (804, 329), (791, 436), (700, 441), (581, 449), (540, 451), (533, 430)], [(488, 455),
  (518, 428), (509, 455)],
         [(846.5, 331), (950, 333), (1022, 341), (1045, 370), (1043, 396), (995, 413), (963, 423), (930, 430), (840.5, 434)]]
SILL = [(480, 668), (503, 663), (537, 659), (562, 648), (590, 640), (650, 636), (700, 632), (800, 627), (870, 622), (930, 623), (995, 635), (1030, 636),
  (1030, 720), (480, 720)]


def shapes_at(k, shapes):
  return [(n, [(x * k, y * k) for x, y in p], c, *[w * k for w in more]) for n, p, c, *more in shapes]


def side_sheet():
  """What is on its side, as the photograph has it; what the lamps add; and the charging port, which is on the left only."""
  k, size = 3, (4500, 3000)
  under = [('poly', SILL, CLAD), ('poly', [(480, 676), (1030, 676), (1030, 760), (480, 760)], BLACK), ('line', [(512, 676), (1020, 676)], BLACK, 1.5),
           ('poly', [(566, 666), (585, 657.5), (640, 653.5), (800, 647), (947, 641), (947, 643), (800, 650), (640, 657.5), (590, 663)], CHROME),
           # the bumpers
           ('poly', [(1225, 600), (1242, 594.5), (1312, 583.5), (1330, 580), (1330, 720), (1225, 720)], CLAD), ('poly', [(150, 655), (176, 657.5), (220,
           659), (252, 671), (262, 690), (262, 760), (150, 760)], CLAD), ('poly', [(150, 676), (187, 677), (214,
           682), (238, 692), (238, 720), (150, 720)], (128, 131, 137))]
  seams = [('line', p, SEAM, 1.3) for p in (
    [(515, 417), (503.5, 456), (494, 495), (492, 527), (496, 570), (501.5, 620), (507, 655), (517, 676)], [(813, 436), (807, 495), (806.5, 553), (803.5,
    612), (804, 676)],
    [(1087, 385), (1123.5, 428), (1126, 441), (1117, 480), (1097, 533)], [(1237, 459), (1201, 541)], [(279, 507), (322, 540)], [(404, 469), (416, 458),
    (429, 444)])]
  glass = [('poly', WINDOWS, BLACK), ('poly', [(1190, 336), (1250, 326), (1340, 400), (1340, 430), (1214, 424), (1156, 376), (1192, 357)], BLACK),
    *[('poly', p, GLASS) for p in PANES], ('line', [(828, 325), (813, 437)], (12, 13, 15), 1.6), ('line', [(1046, 338),
    (1087, 385)], (12, 13, 15), 1.3)]
  bonnet = [('line', [(310, 485.5), (361, 475.5), (404, 469)], (62, 66, 73), 2.2)]
  handles = []
  for x0, y0, x1, y1 in ((719.5, 471, 786, 496), (1020, 457, 1087.5, 481)):
    m = (y0 + y1) / 2
    handles += [('dot', [(x0, y0), (x1, y1)], (128, 132, 140)), ('dot', [(x0 + 1, y0 + .5), (x1 - 1, m + 5)], (164, 169, 177)), ('dot', [(x0 + 9, m + 1),
      (x1 - 9, y1 - 2)], (92, 96, 104)), ('line', [(x0 + 3, m + 1), (x1 - 3, m - 1)], (182, 187, 194), 1.6)]
  tail = [('poly', [(1177, 437), (1193, 429), (1209, 424), (1253, 422), (1300, 425), (1300, 456), (1278, 460), (1215, 458), (1195, 449)], (24, 15, 18))]
  red = [[(1200, 433), (1222, 429), (1256, 429), (1272, 431), (1300, 431.5), (1300, 437.5), (1270, 437), (1254, 433.5), (1222, 433.5), (1206, 437)], [(1300,
    443), (1300, 449.5), (1275, 450), (1262, 454), (1249, 454), (1258, 446.5), (1270, 443.5)]]
  tail += [('poly', [(1199, 439), (1219, 437), (1240, 453), (1222, 453.5)], (66, 15, 18)), ('poly', [(1219, 437), (1250, 437), (1256, 443), (1243, 453)],
    (58, 48, 52)), *[('poly', p, (60, 14, 18)) for p in red]]
  low = [('poly', [(1262, 556), (1276, 546), (1290, 541.5), (1312, 540), (1312, 555), (1290, 554)], (60, 13, 17))]
  day = [('line', [(198, 516.5), (232, 511), (260, 503)], LED, 4.2)]
  head = [('poly', [(190, 511), (222, 499), (259, 487.5), (316, 482.5), (317, 487), (283, 507.5), (199, 520)], BLACK), ('poly', [(203, 510), (262, 491),
    (306, 486), (262, 499), (203, 513)], (112, 117, 125)), ('poly', [(261, 509), (279, 495), (307, 487), (286, 505)], (196, 104, 26)), *day,
          ('poly', [(207, 560), (222, 545), (245, 530), (223, 560), (219, 581), (225, 617), (215, 601), (207, 577)], BLACK), ('dot', [(209, 558), (218,
          580)], (128, 133, 140)),
          ('poly', [(150, 540), (169, 549), (182, 521), (190, 521), (178, 552), (188, 622), (180, 626), (160, 600)], BLACK), ('poly', [(178, 645), (226,
          639), (240, 642), (176, 652)], (180, 185, 193))]
  everything = seams + glass + bonnet + handles + tail + low + under + head
  port = drawing(size, 1, shapes_at(k, [('round', [(408.6, 482.6), (466.4, 540.4)], (110, 114, 122, 200), 15), ('round', [(410, 484), (465, 539)], (0, 0, 0,
    0), 13.6)]))
  light = smooth(drawing(size, 1, shapes_at(k, [('poly', p, (255, 46, 40)) for p in red])), 3.)
  inside = head[1][1]
  front = three(size, 3., *(shapes_at(k, one) for one in ([(n, p, bright(1.), w) for n, p, _, w in day], [('poly', inside, bright(.35))], [('poly', inside,
    bright(.8))])))
  return smooth(drawing(size, 1, shapes_at(k, everything)), 1.8), light[..., :3] * light[..., 3:] + front, (0, 0, 1. / k), smooth(port, 1.5)


def front_sheet():
  """(what is on its face in the front photograph's pixels, what its lamps add)"""
  m, k, size = 745, 3, (4470, 3375)
  body = [('line', [(383, 474), (444, 466), (510, 464), (m + 1, 463)], (112, 116,
          124), 1.8), ('line', [(327, 445), (344, 463), (383, 474)], (112, 116, 124), 1.8),
          ('poly', [(252, 806), (299, 789), (420, 830), (444, 840), (600, 862), (m + 1, 866), (m + 1, 880), (255, 860)], (180, 185, 193))]
  day = [('line', [(311, 502), (374, 514), (439, 518), (453, 510)], LED, 5.), ('line', [(311, 502), (307, 486)], LED, 3.)]
  drl = [('poly', [(286, 498), (272, 470), (270, 450), (304, 457), (322, 454), (351, 470), (411, 484), (458, 505), (461, 513), (442, 527), (397, 522), (304,
    506)],
    BLACK), ('poly', [(312, 470), (345, 476), (408, 491), (446, 508), (376, 508), (316, 494)], (118, 123, 131)),
         ('poly', [(290, 495), (280, 466), (305, 474), (309, 503)], (196, 104, 26)), *day]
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
  # the low beam is the lens in the bumper and the reflectors above it half lit, the high beam all of them
  inside, cells = drl[1][1], [[(322, 477), (346, 481), (346, 494), (324, 490)], [(354, 484), (380, 490), (378, 502), (354, 497)], [(388, 492), (412, 497),
    (420, 505), (386, 504)]]
  low_ = [('poly', inside, bright(.22)), *[('poly', p, bright(.55)) for p in cells], *lens([(317, 614), (349, 642)], .30)]
  high_ = [('poly', inside, bright(.2)), *[('poly', p, bright(1.)) for p in cells], *lens([(317, 614), (349, 642)], .30)]
  lit = three(size, 3., *(shapes_at(k, mirrored(one, m)) for one in ([(n, p, bright(1.), w) for n, p, _, w in day + low], low_, high_)))
  return smooth(sheet, 1.8), lit, (0, 0, 1. / k)


def rear_sheet():
  """(what is on its back in the rear photograph's pixels, its lamps off; what they add)"""
  m, k, (x0, y0), (w, h) = 752, 2, (220, 140), (1064, 820)
  glass = [('poly', [(385, 150), (m, 150), (m, 441), (357, 441), (357, 374), (300, 374), (308, 352), (338, 311), (362, 270), (380, 230)], BLACK),
           ('poly', [(437, 243), (505, 234), (m, 236), (m, 347), (605, 349), (440, 350), (380, 354)], (36, 39, 44)),
           ('poly', [(357, 372), (366, 360), (480, 355), (m, 353), (m, 361), (480, 364), (366, 371)], (72, 76, 83)),
           ('poly', [(357, 375), (480, 367), (m, 364), (m, 396), (480, 398), (357, 400)], (30, 32, 36))]
  case = [('poly', [(240, 369), (298, 369), (312, 378), (353, 381), (353, 441), (240, 441)], (25, 12, 16)),
          ('poly', [(357, 381), (508, 383), (497, 395), (470, 418), (445, 430), (357, 436)], (25, 12, 16)), ('line', [(355, 352), (355, 441)], (8, 8, 9), 2.)]
  bars = [[(300, 372), (309, 381), (322, 386.5), (353, 387.5), (353, 398.5), (306, 398.5), (293, 395), (250, 394), (250, 378), (296, 378)],
          [(353, 405.5), (353, 416.5), (318, 418.5), (309, 428), (250, 427), (250, 413), (290, 413), (304, 406)],
          [(357, 385), (500, 386), (482, 397), (357, 398)], [(357, 405), (458, 402.5), (482, 397), (464, 411), (446, 416), (357, 417.5)]]
  shut = [('line', [(355, 441), (353, 480), (350, 525), (352, 570), (357, 612)], (88, 93, 101), 2.)]
  low, outer = [(388, 617), (466, 628), (449, 661), (388, 648)], [(230, 650), (250, 636), (280, 622), (320, 615), (357, 614), (388, 617), (388, 648), (355,
    641), (320, 638), (290, 640), (260, 648)]
  bumper = [('poly', [(200, 716), (250, 718), (300, 724), (385, 731), (404, 720), (434, 682), (470, 629), (620, 622), (m, 618), (m, 1000), (200, 1000)],
    (27, 29, 32)),
            ('poly', [(404, 722), (434, 684), (472, 631), (620, 624), (m, 620), (m, 732), (600, 736), (470, 738), (400, 736)], (44, 47, 52)),
            ('poly', [(706, 618), (m, 617), (m, 636), (717, 636)], (13, 14, 16)),
            ('poly', [(322, 890), (345, 850), (372, 822), (400, 812), (m, 816), (m, 1000), (322, 1000)], (56, 59, 65)),
            ('line', [(326, 884), (345, 850), (372, 822), (400, 812), (m, 816)], (104, 109, 118), 3.),
            ('poly', [(392, 838), (648, 838), (676, 862), (m, 867), (m, 1000), (380, 1000)], (38, 40, 45)), ('line', [(640, 836), (676, 861), (m, 866)],
            (96, 101, 110), 2.5),
            ('poly', outer, (44, 12, 15)), ('poly', low, (72, 15, 19))]
  wiper = [('poly', [(578, 325), (600, 318), (640, 312), (700, 308), (750, 308), (760, 316), (756, 330), (740, 331), (640, 330), (585, 333)], (14, 15, 17)),
           ('line', [(582, 324), (640, 313), (700, 309), (750, 309)], (62, 66, 72), 2.)]
  plate = [('round', [(657, 451), (847, 533)], (150, 155, 163), 8), ('round', [(658.5, 452.5), (845.5, 531.5)], (201, 205, 212), 7)]
  badge = [('poly', [(738, 414), (766, 414), (762, 446), (742, 446)], (12, 13, 15)), bowtie(m, 394, 120, 43, (166, 173, 182)), bowtie(m, 394, 104, 29, (24,
    26, 29))]
  stop = [('poly', [(662, 160), (842, 160), (838, 194), (666, 194)], (60, 14, 18))]
  back = [('line', [(650, 852), (700, 859), (m, 861)], (118, 123, 131), 9.)]
  at = lambda shapes: shapes_at(k, [(n, [(x - x0, y - y0) for x, y in p], *more) for n, p, *more in shapes])
  size = w * k, h * k
  sheet = drawing(size, 1, at(mirrored(shut + bumper + glass + case + [('poly', p, (60, 14, 18)) for p in bars] + back, m) + stop + wiper + plate + badge))
  word = Image.new('L', (1400, 170), 0)
  ImageDraw.Draw(word).text((20, 10), 'BOLT EUV', font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold Italic.ttf', 120), fill=255)
  word = word.crop(word.getbbox()).resize((157 * k, 13 * k), Image.Resampling.LANCZOS)
  ImageDraw.Draw(sheet).bitmap(((375 - x0) * k, (585 - y0) * k), word, fill=(74, 80, 90, 255))
  red = lambda p: ('poly', p, (255, 46, 40))
  lit = smooth(drawing(size, 1, at(mirrored([red(p) for p in bars] + [red(outer), (*back[0][:2], (235, 240, 255), 9.)], m) + [red(stop[0][1])])), 2.)
  return smooth(sheet, 1.2), lit[..., :3] * lit[..., 3:], (x0, y0, 1. / k)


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


def paint(p, n, sky):
  """The colours of its places p, facing n, with so much sky over them; what its lamps add there; and how it shines."""
  x, y, z = p.T
  wide, beside, flat = np.abs(y), np.abs(n[:, 1]), np.stack([x, np.abs(y), z], 1)
  own = white(n, sky)
  skin = Skin(own.copy(), sky)
  house, lip = arch(x, z, HOUSES[0]), arch(x, z, HOUSES[1])
  near = np.minimum(np.abs(x - HUBS[0]), np.abs(x - HUBS[1])) < .50

  # its windscreen; the edge of its tailgate
  top, side = glass_up(x, wide, z), glass_side(x, wide, z)
  screen = (x > .2) & (np.abs(top) < .012) & (lower(x, wide, z)[1] > .012)
  skin.lay(np.array(BLACK) / 255., screen * soft(x, .335, .345) * soft(-side, .046, .054), .16)
  skin.lay(np.array(GLASS) / 255., screen * soft(x, .375, .385) * soft(-side, .085, .095) * soft(z, 1.185, 1.195), .16)
  skin.lay(np.array(SEAM[:3]) / 255., (np.abs(top) < .012) * (wide < .50) * .8 * (1. - soft(np.abs(x + 1.475 - .10 * wide**2), .0015, .0045)))

  # its sides, its face and its back: they take turns where the car itself turns, whatever is let into it
  end = np.abs(x) > 1.4
  turned = n.copy()
  turned[end] = gradient(lambda p: lower(p[:, 0], np.abs(p[:, 1]), p[:, 2], False)[0], p[end], .004)
  turned /= np.maximum(np.linalg.norm(turned, axis=1), 1e-9)[:, None]
  turned = np.where(((x < 0) & (z > 1.08))[:, None], n, turned)
  face, back = soft(turned[:, 0], .40, .52) * (x > 1.45), soft(-turned[:, 0], .44, .58) * soft(-x, 1.45, 1.6)
  sheet, _, (_, _, k), port = SHEETS['side']
  q = SIDE(flat)[0]
  c = sample(sheet, q[:, 0] / k, q[:, 1] / k)
  beside = np.maximum(beside, np.abs(turned[:, 1]))
  glass = (q[:, 1] < 462) & (c[:, :3].max(1) < .2) & (x > -1.9) & (x < 1.1)
  skin.pictures(p, ((lambda p: SIDE(p * (1, 0, 1) + np.abs(p) * (0, 1, 0)), SHEETS['side'][:3], (1. - face) * (1. - back) * (wide > .42) * soft(beside, .20,
    .34)),
                    (FRONT, SHEETS['front'], face * (x > 1.45)), (REAR, SHEETS['rear'], back * (x < -1.4) * np.where(z > 1.40, soft(-top, .017, .021), 1.))),
                np.where(glass | (x < -1.6) & (z > 1.2), .16, .12))
  skin.lay(own, (x < -1.45) * (wide < .60) * soft(top, -.021, -.017) * soft(n[:, 2], -.5, -.3), .42, False)      # its spoiler
  c = sample(port, q[:, 0] / k, q[:, 1] / k)                 # it charges on the left
  skin.lay(c[:, :3], c[:, 3] * (y > .5) * soft(beside, .4, .6))
  # the lips of its wheel houses
  skin.lay(np.array(CLAD) / 255. * (.80 + .45 * soft(n[:, 2:], -.2, .7)), near * (wide > .70) * (1. - soft(lip, .003, .009)) * (z > .19))

  # what stands out: its rails, its mirrors and its aerial
  black = (np.array([.085, .09, .10]) + .13 * soft(n[:, 2:], .1, 1.)) * (.6 + .4 * sky[:, None])
  skin.lay(black + .10, 1. * (rail(x, wide, z) < .009), .3)
  seen = mirror(x, wide, z) < .004
  skin.lay(own, 1. * seen, .42, False)
  skin.lay(black, seen * (1. - soft(z, 1.092, 1.102)), .3)
  skin.lay(black, seen * soft(-n[:, 0], .55, .65), .3)
  skin.lay(np.array((150, 156, 165)) / 255., seen * soft(-n[:, 0], .80, .90) * (z > 1.085), .3)
  skin.lay(black, 1. * (aerial(x, wide, z) < .003), .3)
  # what nobody shall see
  dark = near * (wide < WIDTH(x) + .02) * np.maximum(1. - soft(house, .003, .008), 0.) * (wide > .50) * (z < .85) + (n[:, 2] < -.6) * (z < .36)
  skin.lay(np.full(3, .035), np.clip(dark, 0., 1.), 0.)
  return skin


SHEETS = {}


def main():
  SHEETS.update(side=side_sheet(), front=front_sheet(), rear=rear_sheet())
  # its upper lamps are for driving; it brakes and turns with the lower ones, and reverses with the one between them
  model(OUT, 'bolt', shape, BOX, paint, {'length': 4.306, 'width': 1.77, 'height': 1.616}, (HUBS, WHEEL_Y, HUB_Z, RADIUS, RIM, .215), wheel_picture,
        lambda x, y, z: {'left': (x < -1.) & (z > .45) & (z < .87) & (y > 0), 'right': (x < -1.) & (z > .45) & (z < .87) & (y < 0),
                         'brake': (x < -1.) & (z > 1.3), 'tail': (x < -1.) & (z > .87) & (z < 1.3), 'reverse': (x < -1.) & (z < .45), 'head': x > 1.})


if __name__ == '__main__':
  main()
