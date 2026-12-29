"""The pictures go to the panel, and what is in them moves, by one even beat (cluster_h264_pipeline.SendBeat)."""
import itertools
import os
from pathlib import Path
import sys
import threading
import time

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

import cluster_h264_pipeline
from cluster_h264_pipeline import SendBeat, _h264_frames, _read_h264_frames
from cluster_layout2_draw import FRAME_TIME_MOST_S, Layout2DrawMixin

FRAME = 1 / 30
SPS, REST = b"\x00\x00\x00\x01\x67", b"\x42\x00\x00\x00\x01\x68\x01\x00\x00\x01\x65"


def sent(late, lost=0, count=900):
  """When each picture goes: late(n) is how long after its beat it is encoded. The encoder has swallowed the first `lost`."""
  beat, out, waits = SendBeat(), [], []
  for n in range(count + 1):
    beat.submitted(n * FRAME)
    if n < lost:
      continue
    due = beat.encoded()
    ready = n * FRAME + late(n)
    out.append(ready if due is None else beat.due(due, ready))
    waits.append(out[-1] - n * FRAME)
  return np.diff(out), waits


@pytest.mark.parametrize("lost", (0, 1))
def test_an_even_beat_from_pictures_that_take_a_different_time_each(lost):
  # As on the Jetson with everything running: every second or third comes with new data of the car and is 10 ms later.
  times = itertools.cycle((0.029, 0.041, 0.031))
  late = [next(times) for _ in range(901)]
  raw = np.diff([n * FRAME + late[n] for n in range(901)])
  assert (raw > 0.040).mean() > 0.3
  gaps, waits = sent(late.__getitem__, lost)
  assert np.abs(gaps[60:] - FRAME).max() < 0.0005
  assert max(waits[60:]) < 0.044, "no later than the slowest needs"


def test_one_that_hangs_does_not_hold_up_the_others():
  gaps, waits = sent(lambda n: 0.4 if n == 100 else 0.030)
  assert max(waits[101:]) <= SendBeat.MOST_S + 1e-6
  assert waits[900] < waits[110] - 0.03, "and it gets shorter again"
  assert np.abs(gaps[110:] - FRAME).max() < 0.0005


def test_a_clock_that_makes_no_sense_waits_for_nothing():
  beat = SendBeat()
  assert beat.due(10.0, 9.0) == 9.0 and beat.due(10.0, 12.0) == 12.0 and beat.hold_s == 0.0
  assert beat.encoded() is None


def test_what_is_read_at_once_is_cut_into_its_frames():
  one, two = SPS + REST + b"\x11" * 50, SPS + REST + b"\x22" * 70
  assert _h264_frames(one) == [one]
  assert _h264_frames(one + two) == [one, two]
  assert _h264_frames(b"\x33" * 9 + two) == [b"\x33" * 9, two], "the end of one before"


def test_a_frame_that_is_written_in_two_parts_is_read_whole(monkeypatch):
  monkeypatch.setattr(cluster_h264_pipeline, "FFMPEG_NEXT_WRITE_S", 5.0)  # a busy computer
  long, short = (SPS + REST).ljust(40000, b"\x11"), SPS + REST + b"\x22" * 70
  out, into = os.pipe()
  first = threading.Event()

  def write():
    os.write(into, long[:32768])
    time.sleep(0.005)
    os.write(into, long[32768:])
    first.wait(5.0)
    os.write(into, short)
    os.close(into)
  thread = threading.Thread(target=write)
  thread.start()
  try:
    assert _read_h264_frames(out, 1 << 20) == [long]
    first.set()
    assert _read_h264_frames(out, 1 << 20) == [short]
    assert _read_h264_frames(out, 1 << 20) == [b""], "over"
  finally:
    thread.join()
    os.close(out)


def test_the_moment_drawn_is_the_beat():
  renderer = Layout2DrawMixin()
  assert abs(renderer._l2_now() - time.monotonic()) < 0.5
  renderer.frame_time = beat = time.monotonic() - 0.010
  assert renderer._l2_now() == beat
  for wrong in (time.monotonic() - FRAME_TIME_MOST_S - 1.0, time.monotonic() + 5.0):
    renderer.frame_time = wrong
    assert abs(renderer._l2_now() - time.monotonic()) < 0.5
