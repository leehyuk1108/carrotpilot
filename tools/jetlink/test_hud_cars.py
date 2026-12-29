import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / part) for part in ('tools/jetlink', 'openpilot/selfdrive/carrot/cluster')]
from cluster_ar import FOCAL
import hud_cars as H


def picture(number=0, size=(1344, 760), stride=None, t=None):
  """bright on the left, blue on the right"""
  (w, h), line = size, stride or size[0] + 64
  y = np.zeros((h, line), np.uint8)
  y[:, :w // 2], y[:, w:] = 200, 99                          # what is beside the picture is not to be seen
  u, v = np.full((h // 2, line // 2), 128, np.uint8), np.full((h // 2, line // 2), 120, np.uint8)
  u[:, w // 4:] = 180
  return SimpleNamespace(frame_id=number, t=number / 20 if t is None else t, size=size, planes=[a.ravel() for a in (y, u, v)],
                         strides=(line, line // 2, line // 2))


@pytest.mark.parametrize('size, k, above, rows', [((1344, 760), 2, 0, 380), ((1928, 1208), 3, 18, 384)])
def test_every_camera_is_made_as_small_as_the_network_wants_it(size, k, above, rows):
  assert size in FOCAL
  out = np.full((3, H.HIGH, H.WIDE), 7, np.uint8)
  assert H.shrink(picture(size=size), out) == (k, above)
  wide = size[0] // k
  assert (out[0, :rows, :wide // 2 - 1] == 200).all() and (out[0, :rows, wide // 2 + 1:wide] == 0).all()
  assert (out[1, :rows, wide // 2 + 1:wide] == 180).all() and (out[2, :rows, :wide] == 120).all()
  assert (out[0, rows:] == 16).all() and (out[0, :, wide:] == 16).all() and (out[1:, rows:] == 128).all() and (out[1:, :, wide:] == 128).all()


def test_a_picture_that_is_none_is_refused():
  one = picture()
  one.strides = (one.strides[0], 100, 100)
  with pytest.raises(ValueError):
    H.shrink(one, np.zeros((3, H.HIGH, H.WIDE), np.uint8))


def said(*all_):
  """what the network says of boxes: (left, top, right, bottom, how sure, {class: how much}), in cells of 16"""
  small, middle = H.WIDE // 8 * (H.HIGH // 8), H.WIDE // 16
  found = np.zeros((small + middle * (H.HIGH // 16) + H.WIDE // 32 * (H.HIGH // 32), 11), np.float32)
  for left, top, right, bottom, sure, kinds in all_:
    x, y = (left + right) / 32, (top + bottom) / 32
    row = found[small + int(y) * middle + int(x)]
    while row[4]:                                             # the same cell: say it from the next one
      x, row = x + 1, found[small + int(y) * middle + int(x) + 1]
    row[:5] = (left + right) / 32 - int(x), y - int(y), np.log((right - left) / 16), np.log((bottom - top) / 16), sure
    for kind, much in kinds.items():
      row[5 + kind] = much
  return found


def test_boxes_come_out_as_they_went_in_and_each_one_once():
  told = H.boxes(said((100, 200, 160, 240, .9, {2: .9}), (103, 201, 161, 241, .7, {2: .9}), (300, 180, 420, 300, .9, {5: .5, 2: .4}),
                      (10, 10, 60, 60, .3, {2: .5})))
  assert [H.KINDS[int(one[0])] for one in told] == ['car', 'truck'] or [H.KINDS[int(one[0])] for one in told] == ['truck', 'car']
  car = next(one for one in told if H.KINDS[int(one[0])] == 'car')
  assert car[2:] == pytest.approx([100, 200, 160, 240], abs=.1) and car[1] == pytest.approx(.81, abs=.01)
  assert next(one for one in told if H.KINDS[int(one[0])] == 'truck')[1] == pytest.approx(.81, abs=.01)      # a van: one or the other, but there


def test_who_rides_is_no_person_of_his_own():
  told = H.boxes(said((200, 200, 240, 260, .9, {3: .9}), (205, 160, 235, 240, .9, {0: .9}), (400, 180, 420, 240, .9, {0: .9})))
  kinds = sorted(H.KINDS[int(one[0])] for one in told)
  assert kinds == ['moto', 'ped']
  assert next(one for one in told if H.KINDS[int(one[0])] == 'moto')[3] == pytest.approx(160, abs=.1)       # as high as the two of them


def test_a_rider_makes_only_the_motorcycle_he_sits_on_taller():
  """two behind each other: the one behind him ends above where the other begins"""
  all_ = H.boxes(said((300, 219, 340, 270, .9, {3: .9}), (305, 185, 335, 212, .9, {3: .9}), (308, 176, 332, 208, .9, {0: .9})))
  assert sorted((round(b[3]), round(b[5])) for b in all_) == [(176, 212), (219, 270)]


def test_nothing_that_is_no_number_comes_out():
  found = said((100, 200, 160, 240, .9, {2: .9}))
  found[5], found[6, 4:], found[7, :4] = np.nan, np.inf, 1e30
  with np.errstate(all='ignore'):
    told = H.boxes(found)
  assert np.isfinite(told).all() and len(told) <= 2
  for what in (np.inf, np.nan):
    endless = said((100, 200, 160, 240, .9, {2: what}), (300, 200, 360, 240, .9, {2: .9}), (400, 200, 460, 240, .9, {2: .9, 5: what}))
    with np.errstate(all='ignore'):
      assert [round(one[2]) for one in H.boxes(endless)] == [300]


PROGRAM = '''#!{python}
import mmap, os, pathlib, struct, sys, time
run, memory = pathlib.Path({run!r}), mmap.mmap(int(sys.argv[-1]), {size})
with open(run / "started", "a") as f: f.write("x")
how = (run / "how").read_text()
say = lambda raw: (sys.stdout.buffer.write(raw), sys.stdout.buffer.flush())
if how.startswith("exit"): sys.exit(int(how[4:]))
if how == "never": time.sleep(60)
if how == "slow": os.close(1); time.sleep(1.4); os._exit(0)
say(struct.pack("<i", -1))
while sys.stdin.buffer.read(1):
  if how == "hang": time.sleep(60)
  if how == "half": say(struct.pack("<i", 1)); time.sleep(60)
  if how == "rubbish": say(struct.pack("<i", 9999)); continue
  one = struct.pack("<i6f", 1, 3, .9, 10, 20, 30, memory[0])
  say(one[:9]); time.sleep(.01); say(one[9:])
'''


@pytest.fixture
def eye(tmp_path, monkeypatch):
  """Stands in for the program: tells of one car whose lower edge is as bright as the first pixel."""
  python = tmp_path / 'python'
  python.write_text(PROGRAM.format(python=sys.executable, run=str(tmp_path), size=H.SIZE))
  python.chmod(0o755)
  made = H.Eye(str(python))
  made.run = tmp_path

  def go(how, seconds=5., until=None, step=1):
    (tmp_path / 'how').write_text(how)
    answers, end, number = [], time.monotonic() + seconds, 0
    while time.monotonic() < end and not (until or (lambda all_: all_))(answers):
      made.look(picture(number))
      if (one := made.found()) is not None:
        answers.append(one)
      number += step
      time.sleep(.002)
    return answers
  made.go = go
  yield made
  made.close()
  for process in made.ending:
    process.wait(5)


def test_it_tells_of_a_picture_in_the_cameras_own_pixels(eye):
  answers = eye.go('well', until=lambda all_: len(all_) > 2)
  t, size, ((kind, sure, *box),) = answers[0]
  assert size == (1344, 760) and kind == 'car' and sure == pytest.approx(.9) and box == [20, 40, 60, 400]
  numbers = [round(t * 20) for t, *_rest in answers]
  assert all(b - a >= H.APART for a, b in zip(numbers, numbers[1:], strict=False))      # every third picture at most
  assert (eye.run / 'started').read_text() == 'x'


@pytest.mark.parametrize('how, said', [('exit1', 'ended with 1'), ('exit75', ''), ('rubbish', '9999 boxes'),
                                       ('hang', 'no answer'), ('half', 'no answer'), ('never', 'no answer')])
def test_one_that_fails_is_tried_again_after_a_while_only(eye, monkeypatch, capsys, how, said):
  monkeypatch.setattr(H, 'SILENT', .3)
  monkeypatch.setattr(H, 'STARTS', .6)
  assert eye.go(how, seconds=8., until=lambda _all: eye.retry > 0) == []
  assert eye.process is None and eye.wait == 2 * H.AGAIN
  assert said in capsys.readouterr().err or not said
  assert eye.go('well', seconds=.3) == [] and (eye.run / 'started').read_text() == 'x'       # not at once
  eye.retry = 0.
  assert eye.go('well') and eye.wait == H.AGAIN                                              # and then as if nothing had been


def test_without_a_python_the_rest_goes_on(eye, capsys):
  eye.python = '/nowhere/python'
  assert eye.go('well', seconds=.2) == [] and eye.process is None and 'No such file' in capsys.readouterr().err


def test_a_broken_picture_stops_nobody_else(eye):
  assert eye.go('well')
  one = picture(1000)
  one.planes = [b'', b'', b'']
  while eye.asked:
    eye.found()
  eye.look(one)
  assert eye.process is None and eye.found() is None


def test_a_picture_without_a_size_or_no_memory_is_the_eyes_own_trouble(eye, monkeypatch):
  assert eye.go('well')
  while eye.asked:
    eye.found()
  eye.look(picture(1000, (0, 760), 64))
  assert eye.process is None
  eye.retry = 0.
  assert eye.go('well')
  monkeypatch.setattr(H, 'shrink', lambda *_: bytearray(1 << 62))
  while eye.asked:
    eye.found()
  eye.look(picture(2000))
  assert eye.process is None


def test_nobody_waits_for_one_that_ends_slowly(eye, monkeypatch):
  monkeypatch.setattr(H, 'STARTS', 9.)
  (eye.run / 'how').write_text('slow')
  slowest, end = 0., time.monotonic() + 5
  while eye.retry == 0 and time.monotonic() < end:
    began = time.monotonic()
    eye.look(picture(0))
    eye.found()
    if (eye.run / 'started').exists():
      slowest = max(slowest, time.monotonic() - began)
    time.sleep(.005)
  assert eye.retry > 0 and slowest < .3


def test_nobody_is_left_behind(eye):
  eye.go('well')
  process, file = eye.process, eye.file
  eye.close()
  assert process.wait(5) != 0 and file.closed and eye.found() is None
  eye.close()


def test_the_jetson_gets_the_network_with_its_licence():
  from tools.jetlink.build_host_bundle import PATHS  # noqa: TID251 - top-level JetLink tools
  halves = sorted(H.ENGINES.glob('*.engine'))
  assert [half.name for half in halves] == ['yolox_tiny.1.trt10.3.0.engine', 'yolox_tiny.2.trt10.3.0.engine']
  for half in halves:
    assert half.read_bytes()[:4] == b'ftrt' and half.stat().st_size > 8e6
    assert any(half.relative_to(ROOT).is_relative_to(path) for path in PATHS)
  assert 'Apache License' in (H.ENGINES / 'LICENSE').read_text() and (H.ENGINES / 'README.md').is_file()


class Jetson:
  """/proc and the time of a Jetson. The driving model gets a picture every 50 ms, in some 25 parts, and is done with it `busy` later. To take
  one in is .9 ms of work, however many parts it has, and to tell what it is .18 ms."""
  def __init__(self, proc, monkeypatch):
    self.proc, self.now, self.pid, self.told, self.counted = proc, 1000., None, {}, (0, 0)
    self.busy, self.twice, self.runs, self.parts, self.ends = .027, True, True, lambda n, at: min(25, 1 + at // .00004), lambda n: 1
    monkeypatch.setattr(H, 'time', SimpleNamespace(monotonic=lambda: self.now, sleep=self.sleep))
    for pid, line in (('88', b'/bin/bash\0-c\0jetlink-server --usb'), ('99', b''), ('101', b'/usr/bin/python3\0x')):
      (proc / pid).mkdir(parents=True)
      (proc / pid / 'cmdline').write_bytes(line)
    (proc / 'meminfo').write_text('')

  def start(self, pid='4242'):
    self.stop()
    self.pid, self.told = pid, {}
    for thread in (pid, '7', '8'):
      (self.proc / pid / 'task' / thread).mkdir(parents=True)
    (self.proc / pid / 'cmdline').write_bytes(b'/opt/jetlink/current/bin/jetlink-server\0--usb')
    self.sleep(0)

  def stop(self):
    if self.pid is not None:
      shutil.rmtree(self.proc / self.pid)
      self.pid = None

  def woken(self):
    """(ns of work, how often) so far: the first thread never, the one that serves the driving model, and one that tells of the temperature"""
    rounds, at = divmod(self.now - 1000., .05)
    busy = self.busy(rounds) if callable(self.busy) else self.busy
    done, again = at >= busy, self.twice and at >= busy + .0017
    parts, all_ = self.parts(rounds, at), self.parts(rounds, .049)
    times = sum(int(self.parts(n, .049) + self.ends(n)) for n in range(self.counted[0], int(rounds))) + self.counted[1]
    self.counted = int(rounds), times
    work = rounds * (1.08e6 if self.twice else 1.02e6) + .9e6 * parts / all_ + .12e6 * done + .06e6 * again
    warm = int((self.now - 1000. + .004) / .09)
    times += int(rounds * self.twice + parts + done * self.ends(rounds) + again)
    return {self.pid: (10 ** 6, 5), '7': (10 ** 9 + int(work) * self.runs, 900 + times * self.runs), '8': (10 ** 7 + 50000 * warm, 70 + warm)}

  def sleep(self, seconds):
    self.now += max(seconds, 0) + 2e-5
    for thread, count in (self.woken() if self.pid else {}).items():
      if self.told.get(thread) != count:
        (self.proc / self.pid / 'task' / thread / 'schedstat').write_text(f'{count[0]} 789 {count[1]}\n')
        self.told[thread] = count

  def look(self, rest, takes=.007):
    """how long it has waited before one of the halves, and how long after the driving model was done with a picture that was, at worst"""
    self.sleep(.15 - (self.now - 1000.) % .15 + float(self.rng.uniform(0, .05)))  # its picture is there
    came, halves = self.now, []
    for _ in range(2):
      rest.wait()
      halves.append((self.now - came, (self.now - 1000.) % .05 - self.busy))
      self.sleep(takes)
      came = self.now
    return max(halves, key=lambda half: half[0])[0], max((after for _, after in halves), key=lambda after: abs(after - .002))


@pytest.fixture
def jetson(tmp_path, monkeypatch):
  made = Jetson(tmp_path / 'proc', monkeypatch)
  made.rng = np.random.default_rng(3)
  return made


@pytest.mark.parametrize('busy, twice', [(.027, True), (.027, False), (.031, True), (.012, True), (.04, False)])
def test_it_looks_once_the_driving_model_is_done_with_a_picture(jetson, busy, twice):
  jetson.busy, jetson.twice = busy, twice
  jetson.start()
  rest = H.Rest(jetson.proc)
  looks = [jetson.look(rest) for _ in range(300)]
  assert all(.001 < after < .0045 for _, after in looks)            # from the first one on
  waited = [waited for waited, _ in looks[1:]]
  assert max(waited) < .106 and sum(one > .056 for one in waited) < (busy > .038) + 1  # and hardly ever longer than one more picture


@pytest.mark.parametrize('parts', [lambda n, at: 2 * (at >= .0) + 23 * (at >= .003), lambda n, at: 24 * (at >= .0) + (at >= .002),
                                   lambda n, at: 2 * (at >= .0) + 23 * (at >= .003 * (n % 7 == 0))])
def test_a_picture_that_comes_in_pieces_is_not_taken_for_one_it_is_done_with(jetson, parts):
  jetson.parts = parts
  jetson.start()
  rest = H.Rest(jetson.proc)
  looks = [jetson.look(rest) for _ in range(300)]
  assert all(.001 < after < .0045 for _, after in looks) and max(waited for waited, _ in looks[1:]) < .056


def test_a_picture_and_its_end_are_told_apart_by_the_work_not_by_how_often_it_is_woken_up(jetson):
  """As a Jetson has it now and then: a picture that comes in with a single wake-up, and four for its end."""
  jetson.parts, jetson.ends = lambda n, at: (1 if n % 5 == 0 else min(25, 1 + at // .00004)), lambda n: 4 if n % 4 == 0 else 1
  jetson.start()
  rest = H.Rest(jetson.proc)
  assert all(.001 < after < .0045 for _, after in [jetson.look(rest) for _ in range(400)])


def test_a_driving_model_that_has_just_begun_is_known_from_its_first_picture_on(jetson):
  jetson.parts, jetson.runs = lambda n, at: 1, False
  jetson.start()
  for n in range(40):
    rest, jetson.runs = H.Rest(jetson.proc), False
    for _ in range(3):
      rest.wait()
      jetson.sleep(.03)
    begins = 1000. + .05 * math.ceil((jetson.now - 1000.) / .05)
    work, times = jetson.woken()['7']
    woken = Jetson.woken
    jetson.woken = lambda work=work, times=times, begins=begins: {**woken(jetson), '7': (  # noqa: B023
      work + 9 * 10 ** 5 * (jetson.now >= begins) + 108 * 10 ** 4 * max(0, int((jetson.now - begins) / .05)),
      times + (jetson.now >= begins) + 3 * max(0, int((jetson.now - begins) / .05)))}
    jetson.sleep(begins - jetson.now + .001 + .0006 * n)
    asked = jetson.now
    rest.wait()
    assert rest.thread is not None and jetson.now - asked > .02     # and it does not look amid that one
    del jetson.woken


class Held:
  """Who is held back, in a Jetson's time. At `opens` s it says that it opens the GPU, and at `ends` s that it is done."""
  def __init__(self, jetson, ends, opens=math.inf):
    self.jetson, self.ends, self.opens, self.told, self.asked, self.answered = jetson, ends, opens, [], False, None

  def go(self, on):
    if not self.told or self.told[-1][1] != on:
      self.told.append((self.jetson.now - 1000., on))

  def heard(self, seconds):
    end = self.jetson.now + seconds
    while True:
      if self.jetson.now - 1000. >= self.opens and not self.asked:
        self.asked = True
        return b'o'
      if self.jetson.now - 1000. >= self.ends:
        assert self.opens == math.inf or self.answered is not None   # else it would wait for ever
        return b''
      if self.jetson.now >= end:
        return None
      self.jetson.sleep(.001)

  def answer(self):
    self.answered = self.jetson.now - 1000.

  def worked(self):
    """what it has worked while it could, in s, had it never waited"""
    ends = [at for at, _ in self.told[1:]] + [self.jetson.now - 1000.]
    return sum(end - at for (at, on), end in zip(self.told, ends, strict=True) if on)


@pytest.mark.parametrize('busy, late', [(.027, 0), (.031, 0), (.031, .003), (.036, 0)])
def test_who_has_to_load_goes_on_only_while_the_driving_model_rests(jetson, busy, late):
  jetson.busy, jetson.parts = busy, lambda n, at: min(25, 1 + (at - late * (n % 3 == 0)) // .00004) * (at >= late * (n % 3 == 0))
  jetson.start()
  held = Held(jetson, 10.)
  H.Rest(jetson.proc).pace(held)
  runs = [(a, b) for (a, go), (b, _) in zip(held.told, held.told[1:], strict=False) if go]
  assert len(runs) > 150 and not held.told[0][1]                     # it is stopped as soon as a driving model is known to be at work
  assert all(a % .05 > busy + .001 and a // .05 == b // .05 for a, b in runs)
  assert .06 < sum(b - a for a, b in runs) / 10 < 1 - busy / .05


@pytest.mark.parametrize('work', [.0122, .0135, .015])
def test_the_gpu_is_opened_so_that_its_work_comes_as_the_driving_model_is_done(jetson, work):
  """As measured: the GPU is at work for it from that much of its own work on, for 13 ms at most."""
  jetson.busy = .031
  jetson.start()
  for n in range(40):
    held = Held(jetson, jetson.now - 1000. + 1., jetson.now - 1000. + .2 + .0013 * n)
    H.Rest(jetson.proc).pace(held)
    left = work
    for (at, on), (end, _) in zip(held.told, held.told[1:], strict=False):
      if on and end > held.answered:
        at = max(at, held.answered)
        if end - at > left:
          break
        left -= end - at
    begins = at + left
    assert begins % .05 > jetson.busy - .003 and begins % .05 + .013 < .0525 and begins - held.answered < .12


def test_who_has_to_load_is_not_held_up_without_a_driving_model_and_at_once_with_a_new_one(jetson):
  jetson.runs = False
  jetson.start()
  for n in range(30):
    now = jetson.now - 1000.
    rest, held = H.Rest(jetson.proc), Held(jetson, now + .5, now + .0117 * n)
    rest.pace(held)
    assert [on for _, on in held.told] == [True] and held.answered - held.opens < H.Rest.COUNTED + .002
  jetson.now, rest, held = 1020., H.Rest(jetson.proc), Held(jetson, 21.)
  rest.pace(held)
  begins = 1021.5                                                    # it begins, and takes in one picture after the other
  work, times = jetson.woken()['7']
  woken = jetson.woken

  def since():
    return max(0, int((jetson.now - begins) / .05 + 1))
  jetson.woken = lambda: {**woken(), '7': (work + since() * 10 ** 6, times + since())}
  held = Held(jetson, 22.)
  rest.pace(held)
  assert [on for _, on in held.told[:2]] == [True, False] and 0 < held.told[1][0] - 21.5 < H.Rest.LOOKS + .002


HELD = '''
import os, sys, time
sys.path[:0] = [{here!r}]
import hud_cars as H
def pace(self, held):
  assert held.heard(10) == b'o'
  held.answer()
  time.sleep(.2)
  held.go(False)
  time.sleep(.4)
  held.go(True)
  held.heard(10)
H.Rest.pace, fork = pace, os.fork
os.fork = lambda: (pid := fork()) and (print(pid, flush=True) or pid)
opens, over = H.hold_back()
opens()
begun = last = time.monotonic()
longest = 0.
while time.monotonic() < begun + 1:
  now = time.monotonic()
  longest, last = max(longest, now - last), now
if len(sys.argv) > 1:
  os.kill(os.getpid(), 9)
over()
try:
  os.waitpid(-1, os.WNOHANG)
except ChildProcessError:
  print(longest, flush=True)
'''


def test_it_is_really_stopped_and_goes_on_and_nobody_is_left(tmp_path):
  (tmp_path / 'held.py').write_text(HELD.format(here=str(H.HERE)))
  answer = subprocess.run([sys.executable, '-B', str(tmp_path / 'held.py')], capture_output=True, text=True, timeout=20)
  assert answer.returncode == 0 and .35 < float(answer.stdout.split()[1]) < .9, answer
  answer = subprocess.run([sys.executable, '-B', str(tmp_path / 'held.py'), 'killed'], capture_output=True, text=True, timeout=20)
  assert answer.returncode == -9                                     # its output is closed: the one beside it has ended too
  with pytest.raises(ProcessLookupError):
    for _ in range(100):
      os.kill(int(answer.stdout), 0)
      time.sleep(.02)


def test_it_keeps_to_a_driving_model_that_takes_longer_now_and_then(jetson):
  jetson.start()
  rest, after = H.Rest(jetson.proc), []
  for n in range(300):
    jetson.busy = .027 + (n % 9 == 0) * .012 + (n > 200) * .004
    after.append(jetson.look(rest)[1])
  assert all(.001 < one < .0045 for one in after)


def test_without_a_driving_model_at_work_it_looks_at_once(jetson):
  rest = H.Rest(jetson.proc)
  assert all(jetson.look(rest)[0] < .001 for _ in range(50))        # its program does not run
  jetson.runs = False
  jetson.start()
  jetson.sleep(H.Rest.AGAIN)
  assert all(waited < .001 for waited, _ in [jetson.look(rest) for _ in range(50)][1:])


def test_it_follows_the_driving_models_program_when_that_starts_anew(jetson):
  jetson.start()
  rest = H.Rest(jetson.proc)
  assert all(after > 0 for _, after in [jetson.look(rest) for _ in range(20)])
  jetson.start('5151')
  assert all(after > 0 for _, after in [jetson.look(rest) for _ in range(20)][1:])  # at first nobody knows which thread serves it
  jetson.stop()
  assert all(jetson.look(rest)[0] < .001 for _ in range(20))
  jetson.start('6161')
  jetson.sleep(H.Rest.AGAIN)
  assert all(after > 0 for _, after in [jetson.look(rest) for _ in range(20)])


def test_it_waits_again_within_a_second_of_the_programs_return(jetson):
  jetson.start()
  rest = H.Rest(jetson.proc)
  for n in range(12):
    for _ in range(5):
      jetson.look(rest)
    jetson.stop()
    for _ in range(3 + n):                                           # looked for and not found, at any time before it is there
      jetson.look(rest)
    jetson.start(str(5000 + n))
    back, looks = jetson.now, []
    while jetson.now < back + 3:
      came = jetson.now
      looks.append((came - back, jetson.look(rest)[1]))
    assert all(.001 < after < .0045 for came, after in looks if came > H.Rest.AGAIN)


def test_a_half_that_would_reach_into_the_next_picture_waits_for_that_ones_end(jetson):
  jetson.start()
  rest, ends = H.Rest(jetson.proc), []
  jetson.busy = lambda picture: .031 if picture % 7 else .043        # it takes long now and then
  for _ in range(300):
    rest.wait()
    ends.append((jetson.now - 1000.) % .05 + .009)
    jetson.sleep(.009 + float(jetson.rng.uniform(0, .05)))
  assert max(ends[1:]) < .05
  jetson.busy = .043                                                 # and always: to wait would be of no use
  looks = [jetson.look(rest, .009) for _ in range(1000)][1:]
  waited = sorted(waited for waited, _ in looks)
  assert waited[-10] < .056 and waited[-1] < .106                    # but every few seconds, to see one come in again
  assert all(.001 < after < .0045 for _, after in looks)             # nor is a picture's end taken for it
  jetson.busy = .031                                                 # and no more
  for _ in range(20):
    jetson.look(rest, .009)
  assert not rest.slow


def test_a_driving_model_that_stops_amid_a_picture_holds_nobody_up_for_long(jetson):
  jetson.start()
  rest = H.Rest(jetson.proc)
  jetson.look(rest)
  counts = jetson.woken()
  jetson.sleep(.1)
  jetson.woken = lambda: {thread: (work + 10 ** 7, count + 60) for thread, (work, count) in counts.items()}
  assert H.Rest.LONGEST - .001 < jetson.look(rest)[0] < H.Rest.LONGEST + .002
  assert all(jetson.look(rest)[0] < .001 for _ in range(5))


def test_it_goes_on_without_what_it_cannot_read(jetson, tmp_path):
  jetson.start()
  rest = H.Rest(jetson.proc)
  jetson.look(rest)
  told = jetson.told = jetson.woken()
  jetson.woken = lambda: told                                        # nothing is written any more
  for thread in ('7', '8', jetson.pid):
    (jetson.proc / jetson.pid / 'task' / thread / 'schedstat').write_text('')
  searched, find = [], rest._find
  rest._find = lambda: searched.append(jetson.now) or find()
  assert all(jetson.look(rest)[0] < .001 for _ in range(20)) and len(searched) < 6
  assert jetson.look(H.Rest(tmp_path / 'none'))[0] < .001            # a Mac


def test_a_thread_that_cannot_be_read_does_not_hide_the_others(jetson):
  jetson.start()
  (jetson.proc / jetson.pid / 'task' / '9').mkdir()
  rest = H.Rest(jetson.proc)
  assert all(.001 < after < .0045 for _, after in [jetson.look(rest) for _ in range(50)])


def test_it_does_not_take_the_memory_a_driving_model_is_built_with(monkeypatch, tmp_path):
  gone = []
  monkeypatch.setattr(H.os, 'nice', lambda _n: 0)
  monkeypatch.setattr(H.os, '_exit', lambda code: gone.append(code) or sys.exit(code))
  monkeypatch.setattr(H, 'MODEL_BUILD', tmp_path)
  with pytest.raises(SystemExit):
    H.serve(0, None)
  monkeypatch.setattr(H, 'MODEL_BUILD', tmp_path / 'none')
  monkeypatch.setattr(H, 'free', lambda: H.RUNS - 1)
  with pytest.raises(SystemExit):
    H.serve(0, None)
  assert gone == [H.BUSY] * 2


TENSORRT = '''
import ctypes, os
import numpy as np
__version__ = "10.3.0"
class Logger:
  ERROR = 0
  def __init__(self, level): pass
class Runtime:
  def __init__(self, log): pass
  def deserialize_cuda_engine(self, raw):
    os.write(1, b"[12/28/2026-14:33:00] [TRT] [E] something is said where the boxes go\\n")
    if raw[:4] != b"good": raise RuntimeError("Failed to deserialize")
    return Half({b"good1": ("yuv", "7", "9"), b"good2": ("9", "7", "found")}[raw])
class Half:
  def __init__(self, names): self.names, self.num_io_tensors = names, 3
  def get_tensor_name(self, i): return self.names[i]
  def get_tensor_shape(self, name): return {"yuv": (1, 3, 384, 672), "7": (1, 2, 3, 4), "9": (1, 5), "found": (1, 5292, 11)}[name]
  def create_execution_context(self): self.at = {}; return self
  def set_tensor_address(self, name, at): self.at[name] = at
  def execute_async_v3(self, stream):
    between = np.ctypeslib.as_array((ctypes.c_float * 24).from_address(self.at["7"]))
    if "yuv" in self.names:
      between[:] = np.ctypeslib.as_array((ctypes.c_float * (3 * 384 * 672)).from_address(self.at["yuv"]))[0]
      return True
    seen = between[23:]
    found = np.ctypeslib.as_array((ctypes.c_float * (5292 * 11)).from_address(self.at["found"])).reshape(5292, 11)
    found[:] = 0
    found[84 * 20 + 30] = [.5, .5, np.log(10), np.log(5), .9, 0, 0, seen[0] / 255, 0, 0, 0]  # a car as sure as the first pixel is bright
    os.write(1, b"[TRT] [W] and again\\n")
    return True
'''
CUDA = '''
import ctypes
class cudaMemcpyKind: cudaMemcpyHostToDevice, cudaMemcpyDeviceToHost = 1, 2
kept = []
def cudaMalloc(size): kept.append(ctypes.create_string_buffer(size)); return 0, ctypes.addressof(kept[-1])
def cudaGetDeviceCount(): return 0, 1
def cudaSetDevice(device): return 0,
def cudaStreamCreate(): return 0, 1
def cudaStreamSynchronize(stream): return 0,
def cudaMemcpyAsync(to, source, size, kind, stream): ctypes.memmove(int(to), int(source), size); return 0,
'''
WRAPPER = '''#!{python}
import pathlib, sys
sys.path[:0] = [{run!r}, {here!r}]
import hud_cars as H
H.free, H.ENGINES = (lambda: 9999), pathlib.Path({run!r})
H.main(int(sys.argv[-1]))
'''


@pytest.mark.parametrize('kept', [(b'good1', b'good2'), (b'good1', b'cut off'), (b'good1',), ()])
def test_the_program_itself_looks_and_what_tensorrt_says_is_no_box(kept, tmp_path, capfd):
  """with a TensorRT and a CUDA that only pretend"""
  (tmp_path / 'cuda/bindings').mkdir(parents=True)
  (tmp_path / 'tensorrt.py').write_text(TENSORRT)
  (tmp_path / 'cuda/bindings/runtime.py').write_text(CUDA)
  for half, raw in enumerate(kept, 1):
    (tmp_path / f'yolox_tiny.{half}.trt10.3.0.engine').write_bytes(raw)
  python = tmp_path / 'python'
  python.write_text(WRAPPER.format(python=sys.executable, run=str(tmp_path), here=str(H.HERE)))
  python.chmod(0o755)
  eye, answers, number, end = H.Eye(str(python)), [], 0, time.monotonic() + 20
  eye.begin()                                                        # before there is a picture
  first = eye.process
  while time.monotonic() < end and len(answers) < 12 and eye.process is first:
    number += 1
    eye.look(picture(number))
    if (one := eye.found()) is not None:
      answers.append(one)
    time.sleep(.005)
  code, said = first.poll(), capfd.readouterr().err
  eye.close()
  if kept[1:] == (b'good2',):
    assert len(answers) == 12 and all(len(found) == 1 and found[0][0] == 'car' and np.isfinite(found[0][1:]).all() for _, _, found in answers)
  else:
    assert not answers and code == H.BUSY and 'no engine here for TensorRT 10.3.0' in said and 'boxes\'' not in said
