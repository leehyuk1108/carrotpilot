"""The frames follow the refresh of the panel's glass (cluster_h264_pipeline.PanelClock)."""
from collections import Counter, deque
from pathlib import Path
import random
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

from cluster_h264_pipeline import FFMPEG_WRITE_BYTES, H264UsbPipeline, PanelClock, _h264_frame_is_whole
from cluster_usb_display import CMD_PLAY_H264_CHUNK, TuringUsbDisplay
from cluster_wifi_display import S3WifiDisplay

GLASS_HZ = 58.255    # TURZX 9.2, measured 2026-12-30
OWN_30_HZ = 29.92    # what it makes of "30 a second"


def shown(fps=30, glass_hz=GLASS_HZ, seconds=150, backlog=0, clock=True, stall=None, deaf=None, slow=None):
  """For how many refreshes each frame is seen, and how many wait after each. Without the clock: as before it, 30.00 a
  second to a panel that takes them by its own timer. (from, to) in seconds: stall, nothing is sent; deaf, no answers;
  slow, a frame takes 1/30 s to draw."""
  rnd, pace = random.Random(1), PanelClock(fps)
  waiting, seen, left = deque([-1] * backlog), [], []
  refresh, own, beat, sent, late = 0.0, 0.0, 0.0, 0.0, deque([pace.interval_s] * 3)
  number, now_seen, answer = 0, None, None

  def within(span, at):
    return span is not None and span[0] <= at < span[1]

  while beat < seconds:
    ready = beat + 0.042 + abs(rnd.gauss(0, 0.0012)) + (rnd.uniform(0.004, 0.012) if rnd.random() < 0.004 else 0.0)
    sent = max(ready, sent + 0.002)
    if within(stall, sent):
      sent = stall[1]
    while refresh <= sent:
      if clock:
        now_seen = waiting.popleft() if waiting else now_seen
      while not clock and own <= refresh:
        now_seen = waiting.popleft() if waiting else now_seen
        own += 1 / OWN_30_HZ
      seen.append((refresh, now_seen))
      refresh += 1 / glass_hz
    waiting.extend([number] * (1 + pace.answered(None if within(deaf, sent) else answer, sent) if clock else 1))
    left.append((sent, len(waiting)))
    number, answer = number + 1, len(waiting) % 256
    late.append(pace.interval_s if clock else 1 / fps)       # what is told now is for a frame some later
    interval = late.popleft()
    beat += max(interval, 1 / 30) if within(slow, beat) else interval
  return seen, left, pace


def times(seen, since):
  counts = Counter(number for at, number in seen if at > since)
  numbers = sorted(counts)[1:-1]
  assert numbers == list(range(numbers[0], numbers[-1] + 1)), "none left out"
  return Counter(counts[n] for n in numbers)


def test_what_it_was_before():
  seen, left, _ = shown(clock=False)
  counted = times(seen, 20.0)
  assert 1.3 < counted[1] / 130 < 1.9, "a hitch about 1.6 times a second"
  assert left[-1][1] - left[0][1] >= 11, "and always later"


@pytest.mark.parametrize("glass_hz", (57.6, GLASS_HZ, 59.94, 60.3))
def test_every_frame_is_there_for_two_refreshes(glass_hz):
  seen, left, clock = shown(glass_hz=glass_hz)
  assert set(times(seen, 20.0)) == {2}
  assert {n for at, n in left if at > 20.0} <= {3, 4}
  assert clock.refresh_hz == pytest.approx(glass_hz, rel=0.004)


@pytest.mark.parametrize("fps, copies", ((60, 1), (45, 2), (40, 2), (30, 2), (25, 3), (20, 3), (10, 6), (5, 12)))
def test_the_other_rates(fps, copies):
  assert PanelClock(fps).copies == copies
  assert set(times(shown(fps=fps)[0], 30.0)) == {copies}


def test_what_has_piled_up_goes():
  seen, left, _ = shown(backlog=30)
  assert next(at for at, n in left if n <= 6) < 2.0
  assert set(times(seen, 25.0)) == {2}


def test_after_it_hung():
  seen, left, _ = shown(stall=(60.0, 60.3))
  assert max(n for at, n in left if at > 61.5) <= 6
  assert set(times(seen, 65.0)) == {2}


def test_a_much_slower_glass_is_found_too():
  seen, left, _ = shown(glass_hz=50.0, seconds=240)
  assert set(times(seen, 180.0)) == {2} and max(n for _, n in left) <= 9


def test_answers_that_stay_away_for_a_minute():
  seen, left, _ = shown(deaf=(60.0, 120.0), seconds=200)
  assert max(n for _, n in left) <= 12, "the last one that came does not count again and again"
  assert set(times(seen, 150.0)) == {2} and {n for at, n in left if at > 150.0} <= {3, 4}


def test_more_than_the_answer_can_say():
  clock = PanelClock(30)
  assert [clock.answered(answer, 0.034 * i) for i, answer in enumerate((250, 254, 2, 6, 1, 250, 200, 140, 80, 20, 3))] == [0] * 10 + [1]


def test_slow_drawing_is_not_taken_for_the_panel():
  seen, left, clock = shown(fps=60, slow=(40.0, 70.0), seconds=110)
  assert clock.refresh_hz == pytest.approx(GLASS_HZ, rel=0.004)
  assert max(n for at, n in left if at > 70.0) <= 5
  assert set(times(seen, 85.0)) == {1}


def test_without_answers_it_stays_near():
  clock = PanelClock(30)
  before = clock.interval_s
  assert {clock.answered(None, 0.034 * i) for i in range(100)} == {1}
  assert clock.interval_s == before == pytest.approx(2 / GLASS_HZ, rel=0.001)


class Panel:
  def __init__(self, answers):
    self.sent, self.answers = [], answers

  def take_h264_waiting(self):
    return self.answers.pop(0)


def pipeline(panel, clock):
  line = H264UsbPipeline(panel, 462, 1920, 16, 30, "7M", 1, "ffmpeg", "", "ffmpeg", "libx264", "", "nv12", 0, "cbr", False, 0,
                         False, False, "", False, panel_clock=clock)
  line._send_h264_chunk = lambda chunk, size, source: panel.sent.append(chunk)
  return line


def test_a_frame_is_sent_whole_for_each_refresh_and_the_answer_before_it_counts():
  told, clock, panel = [], PanelClock(30), Panel([None, 3, 4])
  answered = clock.answered
  clock.answered = lambda waiting, at: told.append((waiting, len(panel.sent))) or answered(waiting, at)
  line = pipeline(panel, clock)
  for _ in range(3):
    line._send_frame([b"a", b"b"], 10, True)
  assert panel.sent == [b"a", b"b"] * 6
  assert told == [(None, 1), (3, 5), (4, 9)], "asked after the first write, before an answer to it can be read"
  panel.answers = [100]
  line._send_frame([b"a", b"b"], 10, True)
  assert panel.sent == [b"a", b"b"] * 7, "once, when far too many wait"


def test_a_part_of_a_frame_is_sent_once():
  panel = Panel([])
  pipeline(panel, PanelClock(30))._send_frame([b"a"], 10, False)
  assert panel.sent == [b"a"]
  start = b"\x00\x00\x00\x01\x67"
  assert _h264_frame_is_whole(start + bytes(29000))
  assert not _h264_frame_is_whole(start + bytes(FFMPEG_WRITE_BYTES - 5)), "its rest has not come"
  assert not _h264_frame_is_whole(bytes(7232)), "the rest"


def test_without_the_clock_it_is_sent_once():
  panel = Panel([])
  pipeline(panel, None)._send_frame([b"a", b"b"], 10, True)
  assert panel.sent == [b"a", b"b"]


def test_the_panel_says_how_many_wait():
  answers = [bytes((CMD_PLAY_H264_CHUNK, 0xC8, 0, 0, 0, 0, 0, 0, 7)) + bytes(503), bytes((14, 0xC8)) + b"\x09" * 510, b""]
  panel = TuringUsbDisplay(expected_product_id=0x0092)
  panel._ep_in = type("In", (), {"read": lambda self, size, timeout: answers.pop(0)})()
  assert panel.take_h264_waiting() is None and panel.tells_what_waits
  panel._drain_input(attempts=3)
  assert panel.take_h264_waiting() == 7 and not answers
  assert panel.take_h264_waiting() is None, "told once"
  assert not TuringUsbDisplay(expected_product_id=0x0088).tells_what_waits
  assert not S3WifiDisplay({}, expected_product_id=0x0092).tells_what_waits
