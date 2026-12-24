"""drive_timeline: what one segment's qlog says was shown and done, on the video's clock."""
import bz2
import json
import sys
from types import SimpleNamespace

import pytest
import zstandard

from openpilot.cereal import log
from openpilot.selfdrive.carrot import drive_timeline as dt

T0 = 100.0        # log clock of the first video frame


class Log:
  def __init__(self):
    self.messages = []

  def add(self, service, t, size=None):
    msg = log.Event.new_message()
    msg.logMonoTime = int((T0 + t) * 1e9)
    part = msg.init(service) if size is None else msg.init(service, size)
    self.messages.append(msg)
    return part

  def video(self, seconds):
    for i in range(int(seconds * 20)):
      self.add("qRoadEncodeIdx", i * 0.05 + 0.04).timestampEof = int((T0 + i * 0.05) * 1e9)

  def state(self, start, end, enabled=False, text="", text2="", status="normal", size="small", kind="x/warning"):
    for i in range(round((end - start) * 10)):
      s = self.add("selfdriveState", start + i / 10)
      s.enabled = enabled
      if text:
        s.alertText1, s.alertText2, s.alertStatus, s.alertSize, s.alertType = text, text2, status, size, kind

  def car(self, start, end, accel=0.0, brake=False, gas=False, gear="drive"):
    for i in range(round((end - start) * 10)):
      c = self.add("carState", start + i / 10 + 0.03)
      c.aEgo, c.brakePressed, c.gasPressed, c.gearShifter = accel, brake, gas, gear

  def bytes(self):
    return b"".join(m.to_bytes() for m in sorted(self.messages, key=lambda m: m.logMonoTime))

  def result(self):
    timeline = dt.Timeline()
    for msg in log.Event.read_multiple_bytes(self.bytes()):
      timeline.add(msg)
    return timeline.result()


def kinds(result):
  return [e["kind"] for e in result["events"]]


def test_times_count_from_the_first_video_frame():
  drive = Log()
  drive.add("carControl", -1.0)              # logging starts a second before the first frame
  drive.video(60)
  drive.state(-1.0, 60.0)
  drive.state(20.0, 23.0, text="전방 주의", text2="전방 차량과 접근중", status="userPrompt", kind="phoneLeadClosing/warning")
  result = drive.result()
  assert result["duration"] == pytest.approx(60.0, abs=0.11)
  assert result["spans"] == [[0.0, result["duration"], dt.MANUAL]]
  alert, = result["events"]
  assert (alert["t"], alert["level"], alert["text"], alert["text2"], alert["type"]) == (
    20.0, "warn", "전방 주의", "전방 차량과 접근중", "phoneLeadClosing")


def test_an_alert_the_screen_did_not_show_is_left_out():
  drive = Log()
  drive.video(10)
  drive.state(0, 5, text="차선 변경 중", size="none", kind="laneChange/warning")
  assert drive.result()["events"] == []


def test_the_same_alert_again_within_two_seconds_is_one():
  drive = Log()
  drive.video(20)
  for start in (1.0, 3.5, 12.0):             # 1.5 s and then 7.5 s without it
    drive.state(start, start + 1.0, text="조향 보조 꺼짐", status="userPrompt", kind="belowSteerSpeed/warning")
    drive.state(start + 1.0, start + 1.3)
  events = drive.result()["events"]
  assert [e["t"] for e in events] == [1.0, 12.0]
  assert events[0]["end"] == pytest.approx(4.4, abs=0.11)


def test_a_worse_level_is_an_event_of_its_own():
  drive = Log()
  drive.video(10)
  drive.state(1, 3, text="전방을 보세요", status="userPrompt", kind="promptDriverDistracted/warning")
  drive.state(3, 6, text="즉시 운전하세요", status="critical", kind="driverDistracted/warning")
  assert [e["level"] for e in drive.result()["events"]] == ["warn", "critical"]


@pytest.mark.parametrize("cause, at", [("brake", 10.0), ("brake", 10.2), ("gear", 9.8)])
def test_the_end_of_control_says_what_the_driver_did(cause, at):
  drive = Log()
  drive.video(20)
  drive.state(0, 5)
  drive.state(5, 10, enabled=True)
  drive.state(10, 20)
  drive.car(0, at)
  drive.car(at, at + 2, brake=cause == "brake", gear="neutral" if cause == "gear" else "drive")
  result = drive.result()
  assert kinds(result) == ["engage", "disengage"]
  assert result["events"][1]["cause"] == cause
  assert [s[2] for s in result["spans"]] == [dt.MANUAL, dt.ENGAGED, dt.MANUAL]


def test_cancel_button_and_unknown_cause():
  drive = Log()
  drive.video(20)
  drive.state(0, 5, enabled=True)
  drive.state(5, 8)
  drive.state(8, 12, enabled=True)
  drive.state(12, 20)
  drive.add("onroadEvents", 4.95, 1)[0].name = "buttonCancel"
  ends = [e for e in drive.result()["events"] if e["kind"] == "disengage"]
  assert ends[0]["cause"] == "button"
  assert "cause" not in ends[1]


def test_steering_without_cruise_is_its_own_span():
  drive = Log()
  drive.video(10)
  drive.state(0, 10)
  drive.add("carControl", 3.95).latActive = True
  drive.add("carControl", 6.95).latActive = False
  assert drive.result()["spans"] == [[0.0, 4.0, dt.MANUAL], [4.0, 7.0, dt.STEERING], [7.0, 10.0, dt.MANUAL]]


def test_hard_braking_is_one_event_with_its_peak_and_who_braked():
  drive = Log()
  drive.video(20)
  drive.car(0, 5)
  drive.car(5, 6, accel=-3.4)
  drive.car(6, 7, accel=-1.0)
  drive.car(7, 8, accel=-4.2, brake=True)
  drive.car(8, 12)
  drive.car(12, 12.1, accel=-3.1)            # one sample is a bump, not braking,
  drive.car(12.1, 13.5)
  drive.car(13.5, 13.6, accel=-4.0)          # nor are two of them 1.5 s apart,
  for i in range(6):                         # nor a row of them that lets go in between
    drive.car(16 + i * 0.1, 16.1 + i * 0.1, accel=0.0 if i % 2 else -4.0)
  event, = drive.result()["events"]
  assert (event["kind"], event["peak"], event["driver"]) == ("brake", -4.2, True)


def test_bookmark():
  drive = Log()
  drive.video(10)
  drive.add("bookmarkButton", 4.0)
  assert drive.result()["events"] == [{"t": 4.0, "end": 4.0, "kind": "bookmark"}]


def test_command_writes_one_file_per_segment_and_reads_what_a_cut_off_log_still_has(tmp_path, monkeypatch):
  monkeypatch.setattr(dt, "may_run", lambda: True)
  monkeypatch.setattr(dt, "lowest_priority", lambda: None)
  drive = Log()
  drive.video(60)
  drive.state(0, 60, enabled=True)
  raw = drive.bytes()
  data = zstandard.compress(raw)
  writer = zstandard.ZstdCompressor().compressobj()        # the comma writes block by block; the power goes off after one
  cut_off = writer.compress(raw[:len(raw) // 2]) + writer.flush(zstandard.COMPRESSOBJ_FLUSH_BLOCK) + b"\x00"
  args = []
  for name, content in (("a--0", data), ("a--1", cut_off), ("a--2", b"not a log"), ("a--3", None)):
    (tmp_path / name).mkdir()
    if content is not None:
      (tmp_path / name / "qlog.zst").write_bytes(content)
    args += [str(tmp_path / name), str(tmp_path / f"{name}.json")]
  assert dt.main(args) == 0
  results = [json.loads((tmp_path / f"a--{i}.json").read_text(encoding="utf-8")) for i in range(4)]
  assert [r["v"] for r in results] == [dt.VERSION] * 4
  assert results[0]["duration"] == pytest.approx(60.0, abs=0.11)
  assert results[0]["spans"][0][2] == dt.ENGAGED
  assert not any("error" in r for r in results[:2])
  assert results[1]["duration"] == pytest.approx(30.0, abs=1.0)
  assert results[2]["error"] and results[3]["error"]     # not "nothing came up"


@pytest.mark.parametrize("compress", [bz2.compress, zstandard.compress])
def test_reads_every_stream_of_a_joined_log(compress):
  drive = Log()
  drive.video(10)
  drive.add("bookmarkButton", 9.0)
  data = drive.bytes()
  half = len(data) // 2
  assert dt.decompress(compress(data[:half]) + compress(data[half:])) == data


def test_command_stops_in_the_middle_of_a_segment(tmp_path, monkeypatch):
  drive = Log()
  drive.video(10)
  (tmp_path / "qlog.zst").write_bytes(zstandard.compress(drive.bytes()))
  monkeypatch.setattr(dt, "lowest_priority", lambda: None)
  monkeypatch.setattr(dt, "CHECK_S", 0.0)
  asked = []
  monkeypatch.setattr(dt, "may_run", lambda: asked.append(1) or len(asked) < 20)
  assert dt.main([str(tmp_path), str(tmp_path / "1.json")]) == 3
  assert len(asked) == 20 and not (tmp_path / "1.json").exists()


@pytest.mark.parametrize("offroad, onroad, allowed", [
  (b"1", b"0", True), (b"0", b"1", False), (b"1", b"1", False), (None, b"0", False), (b"1", None, False), (b"x", b"0", False),
])
def test_only_flags_that_say_parked_let_it_read(tmp_path, monkeypatch, offroad, onroad, allowed):
  from openpilot.system.manager import parked
  for key, value in (("IsOffroad", offroad), ("IsOnroad", onroad)):
    if value is not None:
      (tmp_path / key).write_bytes(value)

  class Params:
    def get_param_path(self, key):
      return str(tmp_path / key)
  monkeypatch.setitem(sys.modules, "openpilot.common.params", SimpleNamespace(Params=Params))
  monkeypatch.setattr(parked, "read_state", lambda *args, **kwargs: None)       # no fresh word from the manager
  assert dt.may_run() is allowed


def test_command_stops_when_the_car_leaves_park(tmp_path, monkeypatch):
  monkeypatch.setattr(dt, "lowest_priority", lambda: None)
  answers = iter([True, False])
  monkeypatch.setattr(dt, "may_run", lambda: next(answers))
  assert dt.main([str(tmp_path), str(tmp_path / "1.json"), str(tmp_path), str(tmp_path / "2.json")]) == 3
  assert (tmp_path / "1.json").exists() and not (tmp_path / "2.json").exists()
