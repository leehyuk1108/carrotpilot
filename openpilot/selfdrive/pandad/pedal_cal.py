"""Makes the firmware for a comma pedal in a car nobody measured one in yet (Carrot Web, "pedal calibration").

What the car gets to see is measured, not assumed: the engine computer says over OBD which voltages arrive from the accelerator's
two sensors (mode 01 PID 49 and 4A, one step is 5 V / 255), first with the stock plug, then through the pedal. The pedal has a
firmware for that second part which passes both sensors on 1:1 and reports them, so one press gives both its input and what
its output becomes at the engine computer. From these come two tables, input to output, that make the car see its own accelerator.

table.bin is BearTech's bolt22-23_pedal_avg app, which drives in cars, with its two calibration formulas replaced by a table
lookup (made by make_table.py in bolt-euv-pedal-fw). Everything else, like the averaging, CAN and the timeout, is untouched.
"""
import base64
import hashlib
import json
from pathlib import Path
import struct

BASE = Path(__file__).resolve().parent / 'pedal_fw' / 'table.bin'
BASE_SHA256 = '39e80ae053c575150ce2ae6135b3f3842c79fad9a2a1bd3885f8d9a6b826eea0'
KEY = Path(__file__).resolve().parents[3] / 'panda' / 'certs' / 'debug'   # public on purpose; the pedal's bootloader takes it
KNOTS, STEP = 129, 32                 # of 12 bit ADC counts
TABLES = -8 - 4 * KNOTS               # before the version at the end
SWAP = ((0x414, '6769', 'a769'), (0x416, 'a669', '6669'),               # 0x201: which channel comes first
        (0x396, 'abf80c90', 'abf80e90'), (0x39a, 'abf80ec0', 'abf80cc0'))   # 0x200: the same for the command
FULL_SCALE = 4095
READ = 252.                           # steps that are surely not the end of the engine computer's converter

MEASURE, FITTED = IMAGES = ('measure', 'fitted')   # for pedal_flash
SESSION = Path('/data/hl-pedal-cal.json')           # how far it is, what was measured and the tables
VIN = (0x514, 0x4e1)      # GM: characters 2 to 9 and 10 to 17
LOW_FIRST = ('GNE',)      # VIN from character 2. openpilot has the Traverse's low sensor first on CAN, and GM's others' last

# Steps the engine computer sees of one DAC count: 0.082 (1.61 mV) in every pedal measured. Another maker's may do it another way: what
# it does is measured, input and output at once, so no foot can get that wrong.
GAIN = (0.055, 0.115)
OFFSET = 12.        # steps
MATCH = 2.          # steps a straight line may miss the half pressed pedal by
# GM's accelerators read 0.94 to 1.04 V at rest and 4.1 to 4.3 V pressed. Much else is a pedal that is still in between
REST = (40., 57.)   # steps
FULL = (185., 240.)
TRAVEL = 145.             # less was not to the floor: 163 in a Traverse, 166 in a Bolt EUV
REST_SHARE = 0.25         # of full, at most: 0.228 in a Traverse, 0.242 in a Bolt EUV. More, and something still pressed it a little.
RATIO = (0.45, 0.55)      # of the two sensors' travel, GM's 2:1
PAIR = 4.                 # steps, and through zero
SLOPE = (0.7, 2.3)        # output per input count
# The high sensor's input: counts per volt, and counts at 0 V. The resistors on the board make them, not the driver, so for a board
# that was measured before the high table comes from here and not from two presses that nobody can make equally deep. BearTech's one
# for the Bolt (394 and -19 measured in a Bolt EUV, 402 in their own app for it, and higher is weaker) and the one in a Traverse
# (614 to 619: half of 4096 / 3.3 V, as comma made it first).
BOARDS = ((400., -19.), (619., 0.))
# Any other comma pedal is taken as it was measured. What tells a short press from a board is the pedal at rest: 0 V make no counts,
# or a few less than none. So the line from there to the floor starts at zero or below. When a press says otherwise, or hardly less, it
# is drawn from a little below zero: that makes a pedal at most 3% weaker, and one that was not pressed to the floor not stronger.
# A foot on the stock pedal at rest moves that start down by a quarter more than it pressed, and would stay in the finished pedal: so
# it may not be further down than on the Bolt's board (-2.4), its spread and the engine computer's rounding.
ZERO = (-3.8, 1.3)  # steps
BELOW = 10.         # counts
# A known board tells how far the pedal is up. When that is where a GM accelerator rests (0.94 V, and the board's own spread), and less
# comes at the floor, it is rather a short press, whatever a foot made of the stock pedal at rest.
LEAST_REST = 44.
OVER_REST = 4.
SPREAD = 0.05             # a board may have this much more, and a press be this much shorter
SHORT = 0.25              # further off it is not the press
AT_REST = (-3., 2.)       # steps the board makes of the pedal at rest, over what the stock one gave
VOLT = 255 / 5            # steps
ABOVE = 3.                # steps over the stock pedal's most, where the output stops, whatever comes in
AT_FLOOR = -10., 3.       # steps the finished pedal may be off the stock one there
BACK = 1.5                # steps more that it puts out at rest than when it was made: not the pedal it was made for
DEEP = 2.5                # and that much the pedal itself may put out more. Where its output stops nobody knows how much stronger it
                          # is on the way: an unknown board, or it was not pressed as far when it was measured.
# Only the low sensor goes further when it is shorted (255 steps, 2.3 times its most), and has to pass on as one: no press reads
# like that. The high one has no such room (1.16 times), and a normal press must never be taken for it. Shorted alone it does not
# fit the low one, unless the pedal is at the floor, where it would read the same anyway.
SHORTED_LOW = 1.7
# One in five frames of a Traverse's pedal at rest had the low output off by up to 36 of 287 counts, and by 60 at the floor, mostly
# alone. Of five the middle one was within 3% but once in 300.
NEAR = 5
BINS = 12
# How far the high sensor's input may be off a straight line against the low one's, as a share of the way. In a Bolt EUV's pedal the
# low input sags by 7% towards the floor. The other way round it would be the high one, and halfway the car would see too much.
BENT = (-0.12, 0.03)
# How far the finished pedal's low output may be off its high one on the way, in steps: the middle of what one part of the way gave.
# It was 1.4 in a Traverse's, tuned by hand. In a third of a part it was 4.5: so narrow a bend looks like a good pedal that moves.
ASIDE = 3.
SKIP = 12.                # and in one frame, against those around it. There it was 4.9 at most, in 7177 of them.
BLIP = 8.                 # steps that one frame or two may be past those before and after them. There that was 2.3.
SUNK = 0.12               # of what it gives at rest: so far below it no foot brings it. There it was 0.035.
DEAD = 110                # counts of a pedal that is powered but not on the accelerator, at most 57. On it the low sensor gives 170 or more.


class CalError(Exception):
  def __init__(self, code, detail=''):
    super().__init__(detail or code)
    self.code = code


# ***** the car and what is known about its pedal *****

def vin(frames):
  text = b''.join(frames[address][1] for address in VIN if address in frames)
  return text.decode() if len(text) == 16 and text.isalnum() else None


def car_mark(frames):
  """Tells cars apart without keeping the VIN."""
  text = vin(frames)
  return hashlib.sha256(text.encode()).hexdigest()[:16] if text else None


def session():
  try:
    value = json.loads(SESSION.read_text())
    return value if isinstance(value, dict) and value.get('version') == 1 else {}
  except (OSError, ValueError):
    return {}


def is_car(frames):
  mark = car_mark(frames)
  return mark is not None and mark == session().get('car')


def image(key, made=None):
  """made: the session it comes from, the one on disk by default."""
  if key == MEASURE:
    return through()
  made = (session() if made is None else made).get('fit') or {}
  return build(*made['tables'], made['swap'])


# ***** firmware *****

def _private_key():
  """n and d of the PKCS#1 key, without a crypto library."""
  der = base64.b64decode(''.join(line for line in KEY.read_text().splitlines() if '-----' not in line))
  values, at = [], 0
  def head(at):
    size, at = der[at + 1], at + 2
    if size & 0x80:
      size, at = int.from_bytes(der[at:at + (size & 0x7f)], 'big'), at + (size & 0x7f)
    return size, at
  _, at = head(at)
  while at < len(der) and len(values) < 4:   # version, n, e, d
    size, at = head(at)
    values.append(int.from_bytes(der[at:at + size], 'big'))
    at += size
  return values[1], values[3]


def sign(app):
  n, d = _private_key()
  digest = b'\x00\x01' + b'\xff' * 0x69 + b'\x00' + hashlib.sha1(app[4:]).digest()
  return app + pow(int.from_bytes(digest, 'big'), d, n).to_bytes(128, 'big')


def build(first, second, swap=False):
  """The signed app. first and second are the tables of ADC10 and ADC11; swap reports and takes ADC11 first on CAN."""
  app = bytearray(BASE.read_bytes())
  if hashlib.sha256(app).hexdigest() != BASE_SHA256:
    raise CalError('image', 'damaged image')
  for table in (first, second):
    if len(table) != KNOTS or min(table) < 0 or max(table) > FULL_SCALE + 1 or any(b < a for a, b in zip(table, table[1:], strict=False)):
      raise CalError('image', 'bad table')
  app[TABLES:-8] = struct.pack(f'<{2 * KNOTS}H', *first, *second)
  if swap:
    for at, old, new in SWAP:
      old, new = bytes.fromhex(old), bytes.fromhex(new)
      if app[at:at + len(old)] != old:
        raise CalError('image', 'unexpected code')
      app[at:at + len(new)] = new
  return sign(bytes(app))


def through():
  """Both sensors as they are, for measuring."""
  return build(*[[STEP * knot for knot in range(KNOTS)]] * 2)


# ***** the fit *****

def line(points):
  """Least squares y = gain * x + offset."""
  mx, my = (sum(point[axis] for point in points) / len(points) for axis in (0, 1))
  spread = sum((x - mx) ** 2 for x, _ in points)
  if spread <= 0:
    raise CalError('travel', 'no travel')
  gain = sum((x - mx) * (y - my) for x, y in points) / spread
  return gain, my - gain * mx


def inside(value, limits):
  return limits[0] <= value <= limits[1]


def check_stock(stock):
  """The car's own sensors: rest, half and full, each {'high', 'low'} in steps. Returns low = gain * high + offset."""
  rest, half, full = (stock[name] for name in ('rest', 'half', 'full'))
  if not inside(rest['high'], REST) or full['high'] > FULL[1]:
    raise CalError('stock', f"{rest['high']:.1f} to {full['high']:.1f}")
  if full['high'] < FULL[0] or full['high'] - rest['high'] < TRAVEL or rest['high'] > REST_SHARE * full['high']:
    raise CalError('travel', f"{rest['high']:.1f} to {full['high']:.1f}")
  gain, offset = line([(value['high'], value['low']) for value in (rest, half, full)])
  if not inside(gain, RATIO) or abs(offset) > PAIR or any(abs(gain * value['high'] + offset - value['low']) > MATCH for value in (rest, half, full)):
    raise CalError('stock', f'low = {gain:.3f} * high + {offset:.1f}')
  return gain, offset


def middle(values):
  return sorted(values)[len(values) // 2]


def settled(frames):
  """What the pedal says, from its newest NEAR frames: the middle of each output. In between it follows the foot like one frame does."""
  return tuple(middle(values) for values in zip(*frames, strict=True))


def curve(pairs, low, high):
  """What the high sensor reads at each reading of the low one: [(low, high)], rising, from rest to full. pairs: what the pedal
  saw on the way. low and high: (rest, full)."""
  width = (low[1] - low[0]) / BINS
  bins = [[] for _ in range(BINS)]
  for a, b in pairs:
    bins[min(BINS - 1, max(0, int((a - low[0]) // width)))].append((a, b))   # also what is past the ends, or only spikes were left there
  points = [(low[0], high[0])]
  slope = (high[1] - high[0]) / (low[1] - low[0])
  missed = 0
  for index, found in enumerate(bins):
    if len(found) < 3:
      missed += 1
      if missed > 3:
        raise CalError('slower', f'nothing seen around {low[0] + index * width:.0f}')
      continue
    missed = 0
    x = middle([a for a, _ in found])
    y = slope * x + middle([b - slope * a for a, b in found])   # each by itself: a spike of one sensor would pair with another frame
    if x > points[-1][0] + width / 2 and x < low[1] - width / 2:   # closer, what the two say is off by counts for more than the way
      points.append((x, y))
  points.append((low[1], high[1]))
  for a, b in points:
    if not inside((b - high[0] - slope * (a - low[0])) / (high[1] - high[0]), BENT):
      raise CalError('curve', f'{a:.0f}, {b:.0f} is off the line')
  for a, b in zip(points, points[1:], strict=False):
    if not 0.4 * slope < (b[1] - a[1]) / (b[0] - a[0]) < 2.5 * slope:
      raise CalError('curve', f'{a} to {b}')
  return points


def along(points, x):
  """Between the points, and past both ends as the whole of them runs: a sensor that breaks still reads like a broken one."""
  if x <= points[0][0] or x >= points[-1][0]:
    end = points[0] if x <= points[0][0] else points[-1]
    return end[1] + (x - end[0]) * (points[-1][1] - points[0][1]) / (points[-1][0] - points[0][0])
  for a, b in zip(points, points[1:], strict=False):
    if x <= b[0]:
      return a[1] + (x - a[0]) * (b[1] - a[1]) / (b[0] - a[0])


def input_volts(stock, highs):
  """What the high sensor gives (steps) as a function of its input counts, how many of them a volt was seen to make, and whether that
  board was known before. highs: those at rest and at the floor."""
  rest, full = stock['rest']['high'], stock['full']['high']
  seen = (highs[1] - highs[0]) * VOLT / (full - rest)
  said = f'{seen:.0f} counts per volt, {highs[0]:.0f} at rest'
  def line(at, steps, used):   # through that point
    return lambda x: steps + (x - at) * VOLT / used
  for gain, zero in BOARDS:
    used = max(gain, seen)   # more counts per volt make a weaker pedal: that is believed, the other way not
    if abs(seen / gain - 1) <= SPREAD and inside(line(zero, 0., used)(highs[0]) - rest, AT_REST):
      return line(zero, 0., used), seen, True
    if -SHORT < seen / gain - 1 <= SPREAD and LEAST_REST < line(zero, 0., gain)(highs[0]) < rest + OVER_REST:
      raise CalError('travel' if seen / gain - 1 < -SPREAD else 'board', f'{said}: {gain:.0f} is known')
  zero = highs[0] * VOLT / seen - rest
  if not inside(zero, ZERO):
    raise CalError('board', f'{said}, {zero:.1f} steps at 0 V')
  return line(highs[0], rest, max(seen, (highs[0] + BELOW) * VOLT / rest)), seen, False


def fit(stock, raw, high_first=True):
  """The tables for this pedal in this car. raw: rest, half and full like stock with also 'x', the pedal's (ADC10, ADC11), and
  'pairs', all of those on the way. high_first: the order openpilot expects on CAN."""
  gain, offset = check_stock(stock)
  rest, half, full = (raw[name] for name in ('rest', 'half', 'full'))
  high = 0 if full['x'][0] > full['x'][1] else 1
  low = 1 - high
  out = {}
  for track, name in ((high, 'high'), (low, 'low')):   # from the pedal's output to what the engine computer reads
    points = [(value['x'][track], value[name]) for value in (rest, half, full)]
    out[name] = line(points)
    if not inside(out[name][0], GAIN) or abs(out[name][1]) > OFFSET or any(abs(out[name][0] * x + out[name][1] - y) > MATCH for x, y in points):
      raise CalError('output', f'{name} = {out[name][0]:.4f} * out + {out[name][1]:.1f}')
    out[name] = (*out[name], points[0][0], points[-1][0])   # and where on that line it was seen
  highs, lows = ((rest['x'][track], full['x'][track]) for track in (high, low))
  if full['high'] > READ:   # it goes on where nobody sees it
    raise CalError('output', f"{full['high']:.0f} steps at the floor")
  volts, per_volt, known = input_volts(stock, highs)
  seen = curve([(pair[low], pair[high]) for pair in raw['pairs']], lows, highs)
  targets = {high: ([(x, volts(x)) for x in highs], out['high']), low: ([(x, gain * volts(y) + offset) for x, y in seen], out['low'])}
  tables = []
  for track in (0, 1):
    points, (per_count, zero, *_) = targets[track]
    counts = [(x, (y - zero) / per_count) for x, y in points]
    slope = (counts[-1][1] - counts[0][1]) / (counts[-1][0] - counts[0][0])
    if not inside(slope, SLOPE):
      raise CalError('slope', f'{slope:.2f}')
    most = stock['full']['high'] + ABOVE   # deeper than it was ever pressed, it still is no more
    most = ((most if track == high else gain * most + offset) - zero) / per_count
    if most > FULL_SCALE:   # it has to be the table that ends there, and not the converter: judge() sees by that how deep it was
      raise CalError('output', f'{most:.0f} counts')
    tables.append([min(FULL_SCALE, max(0, round(value if track == low and x > SHORTED_LOW * lows[1] else min(most, value))))
                   for x, value in ((STEP * knot, along(counts, STEP * knot)) for knot in range(KNOTS))])
  top = (stock['full']['high'] + DEEP - out['high'][1]) / out['high'][0]
  if tables[high][-2] <= top:   # nor may the input's converter end before that, or judge() could not see a pedal that is pressed deeper
    raise CalError('output', f'{highs[1]:.0f} counts at the floor')
  return {'tables': tables, 'swap': (high == 0) != high_first, 'high': high, 'input': round(per_volt, 1), 'known': known, 'top': round(top, 1), 'out': out,
          'gain': round((volts(highs[1]) - volts(highs[0])) / (highs[1] - highs[0]) / out['high'][0], 3)}


def apart(stock, made, high, low):
  """What the finished pedal's high output is in steps, and how far its low one is off that, in its own."""
  gain, offset = check_stock(stock)
  (high_count, high_zero, *_), (low_count, low_zero, *_) = (made['out'][name] for name in ('high', 'low'))
  high = high_count * high + high_zero
  return high, low_count * low + low_zero - gain * high - offset


def broke(stock, made, near, row=NEAR):
  """Whether these frames of the finished pedal, NEAR or less of them, have one without an output, one where they are far off each
  other, or one or two that jump and come back. In the middle of them that would not show, and a sensor that breaks off at one place
  of the way does so only for as long as the foot passes it. row: how many of the newest follow each other without one missing."""
  first, second = settled(near)   # by that, and not by each frame: the high one may fall below the low one
  highs, off = zip(*(apart(stock, made, *(pair if first > second else pair[::-1])) for pair in near), strict=True)
  if min(near[-1]) <= DEAD or len(near) == NEAR and max(abs(miss - middle(off)) for miss in off) > SKIP:
    return True
  for some in (1, 2):   # a foot may have been there and back while none came
    if min(row, len(highs)) > some + 1:
      jumped, ends = highs[-1 - some:-1], (highs[-2 - some], highs[-1])
      if max(min(jumped) - max(ends), min(ends) - max(jumped)) > BLIP:
        return True
  return False


def aside(stock, now, made, pairs):
  """How far the finished pedal's low output is off its high one on the way, in steps, where that is most. now: its 'rest' and
  'full', like stock. pairs: what it said it put out. Both are in one frame: however fast the foot was, it did not move in between,
  as it does while the dongle asks."""
  gain, _ = check_stock(stock)
  rest, full = now['rest']['high'], now['full']['high']
  seen = []
  for pair in pairs:
    high, miss = apart(stock, made, max(pair), min(pair))
    at = (high + miss / gain / 2 - rest) / (full - rest)   # where both say it was, whichever is off
    seen.append((4 * BINS * min(1., max(0., at)), miss))
  worst = 0.
  for start in range(4 * BINS - 3):   # as wide as a part, but one begins in each quarter of it: nothing is split between two
    found = [miss for at, miss in seen if start <= at <= start + 4]
    if len(found) < 3:
      raise CalError('slower', f'too little seen around {25 * start / BINS:.0f}%')
    worst = max(worst, middle(found), key=abs)
  return worst


def judge(stock, now, made=None):
  """The finished pedal against the stock one, from 'rest', 'half' and 'full'. {} when it fits, else what is off and by how much.
  made: what fit() made of it, to see in the pedal's own counts ('most') whether it ever got to where the output stops, and that it
  still makes the same of them: another pedal would only show at the floor, and nobody sees whether it was pressed that far. 'rest'
  in it is what it gave of those when it was finished, for one that is put back."""
  gain, offset = check_stock(stock)
  off = {}
  for name, limits in (('rest', AT_REST), ('full', AT_FLOOR)):
    miss = now[name]['high'] - stock[name]['high']
    if not inside(miss, limits):
      off[name] = round(miss, 1)
  if made and (over := now['full']['most'] - made['top']) > 0:
    off['deep'] = round(over)
  if made and 'rest' in made and (over := (max(now['rest']['x']) - made['rest']) * made['out']['high'][0]) > BACK:
    off['rest'] = round(over, 1)
  for name, (per_count, zero, first, last) in (made or {}).get('out', {}).items():
    for place in ('rest', 'half', 'full'):
      if 'x' in now[place]:
        x = (max if name == 'high' else min)(now[place]['x'])
        miss = now[place][name] - per_count * x - zero
        if abs(miss) > MATCH + max(0., x - last) / (last - first) / 2:   # half a step at the end of the line is more behind it
          off[f"{'half' if place == 'half' else 'out'}_{name}"] = round(miss, 1)   # halfway the foot may have moved between two answers
  worst = max((now[name]['low'] - (gain * now[name]['high'] + offset) for name in ('rest', 'half', 'full')), key=abs)
  if abs(worst) > MATCH:
    off['pair'] = round(worst, 1)
  return off
