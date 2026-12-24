"""구간 공유: frame-aligned driving data (share_bundle) and the comma's upload job (share)."""
import asyncio
import gzip
import json
import os
import struct

import pytest
from aiohttp import web

from openpilot.cereal import log
from openpilot.selfdrive.carrot.server.features.dashcam import share
from openpilot.selfdrive.carrot.server.features.dashcam import share_bundle as sb

ROUTE = "0000023f--ff2039c594"
REAL_PLAYER_TIMELINE = share.player_timeline


@pytest.fixture(autouse=True)
def _player_shows_the_log_times(monkeypatch):
  """Synthetic segments have no player MP4: the player shows their frames at the log's times from 0, and its
  length runs to one frame past the last (as ffmpeg's copy of a qcamera.ts without audio)."""
  def timeline(segment, root, eofs):
    times = sb.frame_times(eofs)
    return times, times[-1] + 1 / sb.FPS
  monkeypatch.setattr(share, "player_timeline", timeline)
FRAME_NS = 50_000_000
T0 = 10_000_000_000


# ------------------------------------------------------------------------------------------ plan_spans
def even(frames):
  """Frame times of a segment with no dropped frames."""
  return [i / sb.FPS for i in range(frames)]


def full(name):
  return even(1200)


def test_plan_spans_inside_one_segment():
  asked = []
  spans = sb.plan_spans([f"{ROUTE}--3"], f"{ROUTE}--3", 10.0, 30.0, lambda n: asked.append(n) or even(1200))
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 200, 599)]
  assert spans[0].frames == 400
  assert asked == [f"{ROUTE}--3"]  # the next segment's log is not read when the range stays inside


def test_plan_spans_runs_into_the_next_segment():
  segs = [f"{ROUTE}--3", f"{ROUTE}--4"]
  spans = sb.plan_spans(segs, f"{ROUTE}--3", 50.0, 70.0, full)
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 1000, 1199), sb.SegmentSpan(f"{ROUTE}--4", 0, 199)]
  assert sum(s.frames for s in spans) == 400


def test_plan_spans_follows_the_segments_real_length():
  # A 58.5 s segment (the player shows 58.5 s): 53..63 s is 110 frames here and 90 in the next.
  segs = [f"{ROUTE}--3", f"{ROUTE}--4"]
  counts = {f"{ROUTE}--3": even(1170), f"{ROUTE}--4": even(1200)}
  spans = sb.plan_spans(segs, f"{ROUTE}--3", 53.0, 63.0, counts.__getitem__)
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 1060, 1169), sb.SegmentSpan(f"{ROUTE}--4", 0, 89)]


def test_plan_spans_refuses_a_range_past_the_end_of_the_route():
  segs = [f"{ROUTE}--3", f"{ROUTE}--4"]
  counts = {f"{ROUTE}--3": even(1200), f"{ROUTE}--4": even(100)}
  with pytest.raises(sb.ShareBundleError, match="not on the device"):
    sb.plan_spans(segs, f"{ROUTE}--3", 50.0, 70.0, counts.__getitem__)


def test_plan_spans_follows_the_frames_times_across_a_dropped_frame():
  # The camera dropped frames 100 and 101: the player shows frame 102's picture at 5.1 s, so 10 s is still
  # the frame taken at 10 s (now at position 198), not position 200.
  times = [i / sb.FPS for i in range(1200) if i not in (100, 101)]
  spans = sb.plan_spans([f"{ROUTE}--3"], f"{ROUTE}--3", 10.0, 20.0, lambda n: times)
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 198, 397)]
  assert times[198] == pytest.approx(10.0)
  # A range that starts inside the gap begins with the next frame there is.
  assert sb.plan_spans([f"{ROUTE}--3"], f"{ROUTE}--3", 5.05, 7.0, lambda n: times)[0].first == 100


def test_plan_spans_puts_the_next_segment_one_frame_after_the_last():
  segs = [f"{ROUTE}--3", f"{ROUTE}--4"]
  times = {f"{ROUTE}--3": [i / sb.FPS + 0.0004 * (i % 3) for i in range(1200)], f"{ROUTE}--4": even(1200)}
  spans = sb.plan_spans(segs, f"{ROUTE}--3", 55.0, 65.0, times.__getitem__)
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 1100, 1199), sb.SegmentSpan(f"{ROUTE}--4", 0, 99)]


def test_plan_spans_holds_the_clip_to_60_seconds_of_frames():
  # Frames 49.95 ms apart in the first segment: 10..70 s would hold 1201 frames by their times.
  segs = [f"{ROUTE}--3", f"{ROUTE}--4"]
  times = {f"{ROUTE}--3": [i * 0.04995 for i in range(1200)], f"{ROUTE}--4": even(1200)}
  spans = sb.plan_spans(segs, f"{ROUTE}--3", 10.0, 70.0, times.__getitem__)
  assert sum(s.frames for s in spans) == sb.MAX_CLIP_FRAMES and spans[0].first == 200


def test_plan_spans_takes_a_whole_minute_that_starts_between_two_frames():
  times = {f"{ROUTE}--4": even(1202)}
  span, = sb.plan_spans([f"{ROUTE}--4"], f"{ROUTE}--4", 0.03, 60.03, times.__getitem__, start_length=lambda: 60.1)
  assert span.frames == sb.MAX_CLIP_FRAMES


def test_plan_spans_refuses_a_second_that_lost_frames():
  times = [i / sb.FPS for i in range(1200) if i not in (205, 206)]
  with pytest.raises(sb.ShareBundleError, match="does not cover"):
    sb.plan_spans([f"{ROUTE}--3"], f"{ROUTE}--3", 10.0, 11.0, lambda n: times)


@pytest.mark.parametrize("segs,start,end,message", [
  ([f"{ROUTE}--3", f"{ROUTE}--5"], 50.0, 70.0, "not on the device"),  # 4 is missing: never skip over it
  ([f"{ROUTE}--3"], 50.0, 70.0, "not on the device"),
  ([f"{ROUTE}--3"], 10.0, 10.5, "too short"),
  ([f"{ROUTE}--3"], 0.0, 60.05, "too long"),
  ([f"{ROUTE}--3"], 60.0, 70.0, "past the segment"),
  ([f"{ROUTE}--3"], float("nan"), 5.0, "bad range"),
  ([f"{ROUTE}--4"], 0.0, 5.0, "not found"),
])
def test_plan_spans_refuses(segs, start, end, message):
  asked = []
  with pytest.raises(sb.ShareBundleError, match=message):
    sb.plan_spans(segs, f"{ROUTE}--3", start, end, lambda n: asked.append(n) or even(1200))
  if message == "not on the device":
    assert asked == [segs[0]]  # the start segment tells where its video ends; nothing past the gap is read


# ------------------------------------------------------------------------------------------ synthetic log
def _event(which, mono, **fields):
  ev = log.Event.new_message()
  ev.logMonoTime = mono
  body = ev.init(which)
  for key, value in fields.items():
    setattr(body, key, value)
  return ev


GOP = 20
HEADER = b"\x00\x00\x00\x01\x40\x01" + bytes(82)   # 88 bytes of parameter sets, a VPS first


def packet_size(i):
  return 300 + (i % 7) * 11


def packet_bytes(i):
  return b"\x00\x00\x00\x01" + bytes([i % 256]) * (packet_size(i) - 4)


def synthetic_segment(frames=60, alerts=((20, 29),), lat_from=10, original_skip=0):
  """One segment of ``frames`` camera frames with carState every 10 ms.

  The wheel angle equals the time in centiseconds since T0, so the value a frame shows names the carState it took.
  The original video (roadEncodeIdx) holds the same camera frames from ``original_skip`` on: its encoder started
  later, so its file and frame numbers differ from the qcamera's while the camera frame ids match.
  """
  """One segment of ``frames`` camera frames with carState every 10 ms.

  The wheel angle equals the time in centiseconds since T0, so the value a frame shows names the carState it took.
  """
  events = []
  init = _event("initData", T0 - 5_000_000, gitBranch="WIP-FR", gitCommit="8e8331b0aa", wallTimeNanos=1_795_000_000 * 10**9)
  init.initData.deviceType = "mici"
  events.append(init)
  cp = _event("carParams", T0 + 400_000_000)  # logged mid-segment, as on the car: the prelude must still see it
  cp.carParams.carFingerprint = "CHEVROLET_TRAVERSE"
  cp.carParams.wheelbase = 3.07
  cp.carParams.steerRatio = 17.7
  cp.carParams.centerToFront = 1.4
  cp.carParams.mass = 2100
  cp.carParams.rotationalInertia = 3500
  cp.carParams.tireStiffnessFront = 200000
  cp.carParams.tireStiffnessRear = 220000
  events.append(cp)
  cal = _event("liveCalibration", T0 + 1_000_000)
  cal.liveCalibration.calStatus = "calibrated"
  cal.liveCalibration.rpyCalib = [0.0, 0.03, -0.01]
  cal.liveCalibration.height = [1.367]
  events.append(cal)
  for k in range(frames * 5 + 5):
    mono = T0 + k * 10_000_000
    events.append(_event("carState", mono, vEgo=10.0, steeringAngleDeg=float(k), steeringPressed=False))
  for i in range(frames):
    eof = T0 + i * FRAME_NS + 3_000_000
    idx = _event("qRoadEncodeIdx", eof + 20_000_000)  # the encoder logs after the frame was taken
    idx.qRoadEncodeIdx.segmentId = i
    idx.qRoadEncodeIdx.timestampEof = eof
    idx.qRoadEncodeIdx.frameId = 5000 + i
    events.append(idx)
    if i >= original_skip:
      n = i - original_skip
      road = _event("roadEncodeIdx", eof + 25_000_000)
      road.roadEncodeIdx.segmentId = n
      road.roadEncodeIdx.timestampEof = eof
      road.roadEncodeIdx.frameId = 5000 + i
      road.roadEncodeIdx.len = packet_size(n)
      road.roadEncodeIdx.flags = sb.KEYFRAME_FLAG if n % GOP == 0 else 0
      events.append(road)
    cc = _event("carControl", eof - 1_000_000, latActive=i >= lat_from)
    cc.carControl.actuators.torque = 0.25
    events.append(cc)
    sd = _event("selfdriveState", eof - 1_000_000, enabled=i >= lat_from)
    if any(a <= i <= b for a, b in alerts):
      sd.selfdriveState.alertText1 = "전방 주의"
      sd.selfdriveState.alertStatus = "userPrompt"
    events.append(sd)
    ctl = _event("controlsState", eof - 2_000_000, curvature=0.01, desiredCurvature=0.012)
    events.append(ctl)
  events.sort(key=lambda e: e.logMonoTime)
  return events


def _build(events, span):
  builder = sb.ClipBuilder()
  got = builder.add_segment(events, span)
  return got, builder.bundle([span], ROUTE)


def test_each_frame_takes_the_state_from_when_the_camera_took_it():
  span = sb.SegmentSpan(f"{ROUTE}--3", 5, 44)
  got, bundle = _build(synthetic_segment(), span)
  assert got == 40 and bundle["frames"] == 40
  for row, frame in enumerate(range(5, 45)):
    eof = T0 + frame * FRAME_NS + 3_000_000
    newest_car_state = (eof - T0) // 10_000_000  # carState at k*10 ms with angle k, logged at or before eof
    assert bundle["series"]["angle"][row] == pytest.approx(newest_car_state)
  assert bundle["series"]["t"][:3] == [0.0, 0.05, 0.1]


def test_bundle_meta_flags_alerts_and_plan_angle():
  span = sb.SegmentSpan(f"{ROUTE}--3", 0, 59)
  _, bundle = _build(synthetic_segment(), span)
  meta = bundle["meta"]
  assert meta["car"] == "CHEVROLET_TRAVERSE"  # carParams arrives at 0.4 s, yet frame 0 already knows the car
  assert meta["device"] == "mici" and meta["branch"] == "WIP-FR" and meta["commit"] == "8e8331b0"
  assert meta["calib"]["height"] == pytest.approx(1.367) and "missing" not in meta["calib"]
  assert meta["startWallMs"] is not None
  assert not any(k in json.dumps(bundle) for k in ("latitude", "longitude", "gpsLocation"))
  flags = bundle["series"]["flags"]
  assert all(not f & sb.FLAG_LAT_ACTIVE for f in flags[:10]) and all(f & sb.FLAG_LAT_ACTIVE for f in flags[10:])
  assert [e["kind"] for e in bundle["events"]][:1] == ["engage"]
  assert bundle["alerts"] == [{"from": 20, "to": 29, "text": "전방 주의", "text2": "", "status": "userPrompt"}]
  plan = bundle["series"]["anglePlan"]
  assert plan[0] is not None and plan[0] < 0  # positive curvature is a left turn; the wheel angle sign follows the car
  assert len(bundle["model"]["frames"]) == 60 and bundle["model"]["frames"][0] is None


def test_each_frame_says_why_openpilot_slowed():
  events = synthetic_segment()
  for ev in events:
    w = ev.which()
    if w == "carState":
      late = ev.logMonoTime >= T0 + 50 * FRAME_NS
      ev.carState.vCruise = 80.0
      ev.carState.vCruiseCluster = 30.0 if late else 80.0   # 36 km/h on a 30 km/h set speed from frame 50
    elif w == "carControl":
      ev.carControl.longActive = ev.logMonoTime >= T0 + 10 * FRAME_NS
  for i in range(60):
    mono = T0 + i * FRAME_NS + 1_000_000
    lp = _event("longitudinalPlan", mono, cruiseTarget=80.0)
    if i < 20:
      lp.longitudinalPlan.longitudinalPlanSource = "lead0"
    elif i < 30:
      lp.longitudinalPlan.xState = 3
      lp.longitudinalPlan.trafficState = 1
    elif i < 40:
      lp.longitudinalPlan.cruiseTarget = 50.0
    elif i < 50:
      lp.longitudinalPlan.cutInEarlyCut = 0.5
    events.append(lp)
    if 30 <= i < 40:
      cm = _event("carrotMan", mono, desiredSpeed=50, desiredSource="cam")
      cand = cm.carrotMan.init("decelerationCandidates", 1)
      cand[0].source, cand[0].speedKph, cand[0].targetKph, cand[0].distanceM = "cam", 50.0, 50.0, 120.0
      events.append(cm)
  events.sort(key=lambda e: e.logMonoTime)
  _, bundle = _build(events, sb.SegmentSpan(f"{ROUTE}--3", 0, 59))
  decel, kph = bundle["series"]["decel"], bundle["series"]["decelKph"]
  codes = sb.DECEL_CODES
  assert decel[:10] == [0] * 10                       # openpilot not controlling the speed yet
  assert set(decel[11:20]) == {codes["lead"]}
  assert set(decel[21:30]) == {codes["red"]} and kph[25] == 0
  assert set(decel[31:40]) == {codes["cam"]} and kph[35] == 50
  assert set(decel[41:50]) == {codes["cutin"]}
  assert set(decel[51:60]) == {codes["set"]} and kph[55] == 30


def test_the_same_alert_twice_is_two_spans():
  span = sb.SegmentSpan(f"{ROUTE}--3", 0, 59)
  _, bundle = _build(synthetic_segment(alerts=((20, 29), (40, 44))), span)
  assert [(a["from"], a["to"]) for a in bundle["alerts"]] == [(20, 29), (40, 44)]
  assert [e["t"] for e in bundle["events"] if e["kind"] == "alert"] == [1.0, 2.0]


# ------------------------------------------------------------------------------------------ share job
def _make_route(tmp_path, numbers, original_frames=0):
  """Segment folders; with ``original_frames`` an fcamera.hevc laid out as loggerd writes it."""
  root = tmp_path / "realdata"
  for n in numbers:
    seg = root / f"{ROUTE}--{n}"
    seg.mkdir(parents=True)
    (seg / "rlog.zst").write_bytes(b"x")
    (seg / "qcamera.ts").write_bytes(bytes([0x47]) + bytes(187) + bytes([0x47]) + bytes(187))
    if original_frames:
      (seg / "fcamera.hevc").write_bytes(HEADER + b"".join(packet_bytes(i) for i in range(original_frames)))
  return root


def test_route_segments_sorted_by_number(tmp_path):
  root = _make_route(tmp_path, [10, 2, 3])
  (root / f"{ROUTE}--x").mkdir()
  (root / "other--route--1").mkdir()
  assert share.route_segments(f"{ROUTE}--3", str(root)) == [f"{ROUTE}--2", f"{ROUTE}--3", f"{ROUTE}--10"]


def test_build_bundle_reads_each_segment_and_lists_sources(tmp_path):
  root = _make_route(tmp_path, [3])
  calls = []

  def reader(path, should_stop):
    calls.append(path)
    return synthetic_segment(frames=60)

  data, meta, spans, sources = share.build_bundle(f"{ROUTE}--3", 0.5, 2.5, root=str(root), reader=reader)
  bundle = json.loads(gzip.decompress(data))
  assert bundle["frames"] == 40 and meta["frames"] == 40 and meta["car"] == "CHEVROLET_TRAVERSE"
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 10, 49)]
  assert meta["video"] == "ts"
  assert [(p.path, p.first, p.last, p.total) for p in sources] == [(str(root / f"{ROUTE}--3" / "qcamera.ts"), 10, 49, 60)]
  assert calls == [str(root / f"{ROUTE}--3" / "rlog.zst")]


def _original_bytes(piece):
  out = b""
  with open(piece.path, "rb") as f:
    for start, end in piece.ranges:
      f.seek(start)
      out += f.read(end - start)
  return out


def test_the_original_video_goes_when_the_device_has_it(tmp_path):
  # The original encoder started 3 frames after the qcamera's: the same camera frames sit 3 packets earlier in its file.
  root = _make_route(tmp_path, [3], original_frames=57)
  data, meta, spans, sources = share.build_bundle(f"{ROUTE}--3", 1.5, 2.5, root=str(root),
                                                  reader=lambda p, stop: synthetic_segment(frames=60, original_skip=3))
  assert meta["video"] == "hevc" and spans == [sb.SegmentSpan(f"{ROUTE}--3", 30, 49)]
  piece = sources[0]
  # qcamera frames 30..49 are original packets 27..46; the piece starts at the keyframe before them (packet 20)
  assert (piece.first, piece.last, piece.total) == (7, 26, 27)
  expected = HEADER + b"".join(packet_bytes(i) for i in range(20, 47))
  assert _original_bytes(piece) == expected and piece.size == len(expected)
  bundle = json.loads(gzip.decompress(data))
  assert bundle["frames"] == 20   # the data stays on the frames picked in the qcamera player


def test_the_qcamera_goes_when_the_original_does_not_match_its_log(tmp_path):
  root = _make_route(tmp_path, [3], original_frames=57)
  with open(root / f"{ROUTE}--3" / "fcamera.hevc", "ab") as f:
    f.write(bytes(100_000))   # more bytes than the log accounts for: offsets cannot be trusted
  _, meta, _, sources = share.build_bundle(f"{ROUTE}--3", 1.5, 2.5, root=str(root),
                                           reader=lambda p, stop: synthetic_segment(frames=60, original_skip=3))
  assert meta["video"] == "ts" and sources[0].path.endswith("qcamera.ts")


def test_the_qcamera_goes_when_the_original_lacks_a_frame(tmp_path):
  root = _make_route(tmp_path, [3], original_frames=57)
  events = [ev for ev in synthetic_segment(frames=60, original_skip=3)
            if not (ev.which() == "roadEncodeIdx" and ev.roadEncodeIdx.frameId == 5040)]
  _, meta, _, _ = share.build_bundle(f"{ROUTE}--3", 1.5, 2.5, root=str(root), reader=lambda p, stop: events)
  assert meta["video"] == "ts"


def test_the_qcamera_goes_while_the_original_is_still_being_written(tmp_path):
  root = _make_route(tmp_path, [3], original_frames=57)
  (root / f"{ROUTE}--3" / "fcamera.hevc.lock").write_bytes(b"")
  _, meta, _, _ = share.build_bundle(f"{ROUTE}--3", 1.5, 2.5, root=str(root),
                                     reader=lambda p, stop: synthetic_segment(frames=60, original_skip=3))
  assert meta["video"] == "ts"


def test_the_original_keeps_the_qcamera_to_fall_back_on(tmp_path):
  root = _make_route(tmp_path, [3], original_frames=57)
  _, meta, _, sources = share.build_bundle(f"{ROUTE}--3", 1.5, 2.5, root=str(root),
                                           reader=lambda p, stop: synthetic_segment(frames=60, original_skip=3))
  low = sources[0].fallback
  assert meta["video"] == "hevc" and low.path.endswith("qcamera.ts") and (low.first, low.last, low.total) == (30, 49, 60)
  assert sources[0].file_size == os.path.getsize(sources[0].path)


def test_the_clip_starts_where_the_player_was_after_dropped_frames(tmp_path):
  # The camera lost frames 10 and 11: at 1.0 s the player shows the frame taken at 1.0 s, now 18th in the file.
  events = [ev for ev in synthetic_segment(frames=60)
            if not (ev.which() == "qRoadEncodeIdx" and ev.qRoadEncodeIdx.segmentId in (10, 11))]
  root = _make_route(tmp_path, [3])
  data, _, spans, _ = share.build_bundle(f"{ROUTE}--3", 1.0, 2.0, root=str(root), reader=lambda p, stop: events)
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 18, 37)]
  eof20 = T0 + 20 * FRAME_NS + 3_000_000
  assert json.loads(gzip.decompress(data))["series"]["angle"][0] == pytest.approx((eof20 - T0) // 10_000_000)


def test_the_clip_starts_where_the_player_shows_the_first_frame_late(tmp_path, monkeypatch):
  # Audio recorded first: the player shows the video's first frame at 0.25 s, so 1.0 s is the 15th frame.
  monkeypatch.setattr(share, "player_timeline", lambda segment, root, eofs: ([0.25 + t for t in sb.frame_times(eofs)], None))
  root = _make_route(tmp_path, [3])
  _, _, spans, _ = share.build_bundle(f"{ROUTE}--3", 1.0, 2.0, root=str(root), reader=lambda p, stop: synthetic_segment(frames=60))
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 15, 34)]


def _box(kind, body, big=False):
  if big:
    return struct.pack(">I4sQ", 1, kind, 16 + len(body)) + body
  return struct.pack(">I4s", 8 + len(body), kind) + body


def _trak(handler, edits=None, frames=60, delta=4500, scale=90000, shifts=None, elst_version=0, rate=1 << 16):
  """One track: handler, edit list [(duration, media time)], frames `delta` apart, composition offsets."""
  stbl = _box(b"stts", bytes(4) + struct.pack(">III", 1, frames, delta))
  if shifts is not None:
    stbl += _box(b"ctts", bytes(4) + struct.pack(">I", len(shifts)) + b"".join(struct.pack(">Ii", 1, o) for o in shifts))
  stbl += _box(b"stsz", bytes(4) + struct.pack(">II", 0, frames))
  minf = _box(b"minf", _box(b"stbl", stbl))
  mdhd = _box(b"mdhd", bytes(12) + struct.pack(">I", scale) + bytes(8))
  mdia = _box(b"mdia", mdhd + _box(b"hdlr", bytes(8) + handler + bytes(13)) + minf)
  edts = b""
  if edits is not None:
    fmt = ">QqI" if elst_version else ">IiI"
    entries = b"".join(struct.pack(fmt, d, m, rate) for d, m in edits)
    edts = _box(b"edts", _box(b"elst", bytes([elst_version]) + bytes(3) + struct.pack(">I", len(edits)) + entries))
  return _box(b"trak", _box(b"tkhd", bytes(84)) + edts + mdia)


def _mp4(*traks, timescale=1000, mvhd_version=0, big_moov=False, length=0):
  mvhd = bytes(4) + bytes(8) + struct.pack(">II", timescale, length) + bytes(80) if mvhd_version == 0 else \
    b"\x01\x00\x00\x00" + bytes(16) + struct.pack(">IQ", timescale, length) + bytes(80)
  moov = _box(b"moov", _box(b"mvhd", mvhd) + b"".join(traks), big=big_moov)
  return _box(b"ftyp", b"isom" + bytes(4)) + moov + _box(b"mdat", bytes(64))


def test_the_player_mp4_says_when_each_frame_shows(tmp_path):
  step = 1 / 20
  cases = {
    # ffmpeg's copy of a qcamera.ts recorded with audio first: the video waits 0.244 s
    "lead": (_mp4(_trak(b"soun", [(4343, 0)], 187, 1024, 44100), _trak(b"vide", [(244, -1), (4000, 0)], 80)), 0.244, step, 80),
    "plain": (_mp4(_trak(b"vide", [(60000, 0)], 1200)), 0.0, step, 1200),
    "no edits": (_mp4(_trak(b"vide", None, 1200)), 0.0, step, 1200),
    "64-bit": (_mp4(_trak(b"vide", [(500, -1), (4000, 0)], 80, elst_version=1), mvhd_version=1), 0.5, step, 80),
    "big moov": (_mp4(_trak(b"vide", [(244, -1), (4000, 0)], 80), big_moov=True), 0.244, step, 80),
    "late": (_mp4(_trak(b"vide", [(5744, -1), (4000, 0)], 80)), 5.744, step, 80),
    "retimed": (_mp4(_trak(b"vide", [(488, -1), (8000, 0)], 80, delta=9000)), 0.488, 2 * step, 80),   # -itsscale 2
    "offset, no edits": (_mp4(_trak(b"vide", None, 80, shifts=[9000] * 80)), 0.1, step, 80),       # -use_editlist 0
  }
  for name, (data, first, gap, frames) in cases.items():
    (tmp_path / name).write_bytes(data)
    times = share.mp4_frame_times(str(tmp_path / name))
    assert times is not None and len(times) == frames, name
    assert times[0] == pytest.approx(first, abs=1e-3) and times[1] - times[0] == pytest.approx(gap), name
  huge = _box(b"trak", _box(b"mdia", _box(b"hdlr", bytes(8) + b"soun" + bytes(13)) + _box(b"minf", _box(b"stbl", _box(
    b"stts", bytes(4) + struct.pack(">III", 1, 4_000_000_000, 1))))))
  refused = {
    "cut by edit": _mp4(_trak(b"vide", [(57999, 45001)], 1170)),               # -ss with -c copy: 10 frames hidden
    "front hidden": _mp4(_trak(b"vide", [(1500, -1), (4000, 90000)], 100)),    # 1 s hidden behind a 1.5 s wait
    "end hidden": _mp4(_trak(b"vide", [(3000, 0)], 100)),                      # 5 s of frames, 3 s shown
    "stts too long": _mp4(_trak(b"vide", [(4000, 0)], 80, delta=4500)[:-200] + bytes(200)),
    "table says more": _mp4(_box(b"trak", _box(b"mdia", _box(b"mdhd", bytes(12) + struct.pack(">I", 90000) + bytes(8)) +
                            _box(b"hdlr", bytes(8) + b"vide" + bytes(13)) + _box(b"minf", _box(b"stbl",
                              _box(b"stts", bytes(4) + struct.pack(">III", 1, 4_000_000_000, 4500)) +
                              _box(b"stsz", bytes(4) + struct.pack(">II", 0, 80))))))),
    "two edits": _mp4(_trak(b"vide", [(1000, 0), (1000, 9000)], 80)),
    "only a wait": _mp4(_trak(b"vide", [(1500, -1)], 100)),
    "slow motion": _mp4(_trak(b"vide", [(4000, 0)], 80, rate=1 << 15)),
    "b-frames": _mp4(_trak(b"vide", [(4000, 9000)], 4, shifts=[9000, 18000, 0, 9000])),
    "TS": bytes([0x47]) + bytes(187),
    "torn": _mp4(_trak(b"vide", [(244, -1), (4000, 0)], 80))[:60],
    "audio only": _mp4(_trak(b"soun", [(4343, 0)], 187, 1024, 44100)),
  }
  for name, data in refused.items():
    (tmp_path / name).write_bytes(data)
    assert share.mp4_frame_times(str(tmp_path / name)) is None, name
  (tmp_path / "audio first").write_bytes(_mp4(huge, _trak(b"vide", [(4000, 0)], 80)))
  assert len(share.mp4_frame_times(str(tmp_path / "audio first"))) == 80   # the audio table is never spelled out


def test_the_player_times_come_from_the_segments_own_mp4(tmp_path):
  root = _make_route(tmp_path, [3])
  seg = f"{ROUTE}--3"
  eofs = [T0 + i * FRAME_NS for i in range(60)]
  mp4 = root / seg / "qcamera.mp4"
  with pytest.raises(share.ShareError, match="맞추지 못했어요"):
    REAL_PLAYER_TIMELINE(seg, str(root), eofs)   # no MP4 the player could have played: no guess, and no ffmpeg run
  mp4.write_bytes(_mp4(_trak(b"soun", [(4343, 0)], 187, 1024, 44100), _trak(b"vide", [(300, -1), (4000, 0)], 60)))
  times, length = REAL_PLAYER_TIMELINE(seg, str(root), eofs)
  assert times[0] == pytest.approx(0.3) and times[59] == pytest.approx(0.3 + 59 / 20) and length is None
  for bad in (_mp4(_trak(b"vide", [(300, -1), (4000, 0)], 54)),       # fewer frames than the log: cut at the front
              _mp4(_trak(b"vide", [(40000, -1), (4000, 0)], 60)),     # a start no recording makes
              _mp4(_trak(b"vide", [(3000, 900000)], 60)),             # every frame hidden by the edit
              _mp4(_trak(b"vide", [(300, -1), (2000, 0)], 60)),       # the last second hidden by the edit
              _mp4(_trak(b"vide", [(1500, -1)], 60)),                 # an edit list that only waits: nothing shows
              b"not an mp4"):
    mp4.write_bytes(bad)
    with pytest.raises(share.ShareError, match="맞추지 못했어요"):
      REAL_PLAYER_TIMELINE(seg, str(root), eofs)


def test_only_the_players_copy_is_marked_as_used(tmp_path, monkeypatch):
  root = _make_route(tmp_path, [3])
  seg = f"{ROUTE}--3"
  eofs = [T0 + i * FRAME_NS for i in range(60)]
  video = _mp4(_trak(b"vide", [(4000, 0)], 60))
  copy = tmp_path / "copy.mp4"
  copy.write_bytes(video)
  monkeypatch.setattr(share, "cache_path", lambda kind, segment, ext: str(copy))
  os.utime(copy, (1000, 1000))
  assert REAL_PLAYER_TIMELINE(seg, str(root), eofs)[0]
  assert os.stat(copy).st_atime > 1000 and os.stat(copy).st_mtime == 1000
  recording = root / seg / "qcamera.mp4"
  recording.write_bytes(video)
  marked = []
  monkeypatch.setattr(share, "take_from_cache", marked.append)
  assert REAL_PLAYER_TIMELINE(seg, str(root), eofs)[0]
  assert marked == []                                       # the recording is only ever read


def test_the_player_length_is_the_movie_duration(tmp_path):
  path = tmp_path / "lead.mp4"
  for version in (0, 1):
    path.write_bytes(_mp4(_trak(b"soun", [(5434, 0)], 234, 1024, 44100), _trak(b"vide", [(244, -1), (5000, 0)], 100),
                          mvhd_version=version, length=5434))
    times, length = share.mp4_timeline(str(path))
    assert len(times) == 100 and length == pytest.approx(5.434)
  root = _make_route(tmp_path, [3])
  (root / f"{ROUTE}--3" / "qcamera.mp4").write_bytes(_mp4(_trak(b"vide", [(4000, 0)], 60, delta=4500 * 61), length=200_000))
  with pytest.raises(share.ShareError, match="맞추지 못했어요"):   # longer than the share sheet takes
    REAL_PLAYER_TIMELINE(f"{ROUTE}--3", str(root), [T0 + i * FRAME_NS for i in range(60)])


def test_the_next_segment_starts_where_the_share_sheet_ends_this_one():
  # The video runs 0.244..60.244 s, the audio (and the player's length) to 61.115 s, and a next segment follows.
  segs = [f"{ROUTE}--3", f"{ROUTE}--4"]
  times = {f"{ROUTE}--3": [0.244 + i / sb.FPS for i in range(1200)], f"{ROUTE}--4": even(1200)}
  inside = sb.plan_spans(segs, f"{ROUTE}--3", 51.0, 61.0, times.__getitem__, start_length=lambda: 61.115)
  assert inside == [sb.SegmentSpan(f"{ROUTE}--3", 1015, 1199)]   # ends before the sheet's boundary: none of --4
  across = sb.plan_spans(segs, f"{ROUTE}--3", 51.0, 62.0, times.__getitem__, start_length=lambda: 61.115)
  assert across == [sb.SegmentSpan(f"{ROUTE}--3", 1015, 1199), sb.SegmentSpan(f"{ROUTE}--4", 0, 17)]


def test_the_sheets_end_of_a_short_segment_is_where_the_next_one_starts():
  # A 1 s segment: the sheet draws its end at 1.0 s, so 0..10 s is its 20 frames and the next segment's first 9 s.
  segs = [f"{ROUTE}--3", f"{ROUTE}--4"]
  times = {f"{ROUTE}--3": even(20), f"{ROUTE}--4": even(1200)}
  spans = sb.plan_spans(segs, f"{ROUTE}--3", 0.0, 10.0, times.__getitem__, start_length=lambda: 1.0)
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 0, 19), sb.SegmentSpan(f"{ROUTE}--4", 0, 179)]
  # Where the segment's end is not known, the range stays in it.
  with pytest.raises(sb.ShareBundleError, match="end is not known"):
    sb.plan_spans(segs, f"{ROUTE}--3", 0.0, 10.0, times.__getitem__, start_length=lambda: None)
  assert sb.plan_spans(segs, f"{ROUTE}--3", 0.0, 1.0, times.__getitem__, start_length=lambda: None) == \
    [sb.SegmentSpan(f"{ROUTE}--3", 0, 19)]


def test_a_range_may_start_in_the_audio_after_the_last_frame():
  # Video to 60.244 s, the player (and the sheet) to 62.601 s: 61..71 s is the next segment's first 8.4 s.
  segs = [f"{ROUTE}--3", f"{ROUTE}--4"]
  times = {f"{ROUTE}--3": [0.244 + i / sb.FPS for i in range(1200)], f"{ROUTE}--4": even(1200)}
  spans = sb.plan_spans(segs, f"{ROUTE}--3", 61.0, 71.0, times.__getitem__, start_length=lambda: 62.601)
  assert spans == [sb.SegmentSpan(f"{ROUTE}--4", 0, 167)]
  with pytest.raises(sb.ShareBundleError, match="past the segment"):
    sb.plan_spans(segs, f"{ROUTE}--3", 62.6, 72.0, times.__getitem__, start_length=lambda: 62.601)


def test_the_last_segments_slack_counts_from_its_last_frame():
  # Video to 60.244 s, player to 61.115 s, no next segment: the slack is 1 s past the video, not past the player.
  times = [0.244 + i / sb.FPS for i in range(1200)]
  seg = [f"{ROUTE}--3"]
  assert sb.plan_spans(seg, seg[0], 51.0, 61.115, lambda n: times, start_length=lambda: 61.115) == \
    [sb.SegmentSpan(seg[0], 1015, 1199)]
  assert sb.plan_spans(seg, seg[0], 51.0, 61.2, lambda n: times, start_length=lambda: 61.115)[-1].last == 1199
  with pytest.raises(sb.ShareBundleError, match="not on the device"):
    sb.plan_spans(seg, seg[0], 51.0, 62.0, lambda n: times, start_length=lambda: 61.115)


def test_the_sheets_end_reaches_the_plan(tmp_path, monkeypatch):
  # The sheet drew the end at 2.0 s of a 3 s segment: 1..4 s takes 1..2 s here and the rest from the next segment.
  root = _make_route(tmp_path, [3, 4])
  _, _, spans, _ = share.build_bundle(f"{ROUTE}--3", 1.0, 4.0, root=str(root), sheet_end=2.0,
                                      reader=lambda p, stop: synthetic_segment(frames=60))
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 20, 39), sb.SegmentSpan(f"{ROUTE}--4", 0, 39)]
  assert [share._sheet_end(v) for v in (61.1, "1.5", None, "x", float("nan"), 0, -1, 181, True, 10 ** 400)] == \
    [61.1, 1.5, None, None, None, None, None, None, None, None]
  with pytest.raises(web.HTTPBadRequest):
    share._number(10 ** 400)


def test_without_the_sheets_end_the_range_stays_in_the_segment(tmp_path):
  # The sheet did not know the player's length (it showed no next segment): only the start segment is shared.
  root = _make_route(tmp_path, [3, 4])
  reader = lambda p, stop: synthetic_segment(frames=60)
  _, _, spans, _ = share.build_bundle(f"{ROUTE}--3", 1.0, 3.0, root=str(root), reader=reader)
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 20, 59)]
  with pytest.raises(share.ShareError, match="영상 길이를 확인하기 전"):
    share.build_bundle(f"{ROUTE}--3", 1.0, 4.0, root=str(root), reader=reader)


def test_a_frame_shown_just_before_the_sheets_end_is_in():
  # A copy played fast: 100 frames in 2 s, the last at 1.98 s. Across the end at 2.0 s it stays in.
  segs = [f"{ROUTE}--3", f"{ROUTE}--4"]
  times = {f"{ROUTE}--3": [i * 0.02 for i in range(100)], f"{ROUTE}--4": even(1200)}
  spans = sb.plan_spans(segs, f"{ROUTE}--3", 0.0, 10.0, times.__getitem__, start_length=lambda: 2.0)
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 0, 99), sb.SegmentSpan(f"{ROUTE}--4", 0, 159)]


def test_a_retimed_player_video_shares_the_frames_it_shows(tmp_path, monkeypatch):
  # A copy played at half speed (-itsscale 2): 1..3 s on screen holds frames 10..29, not the log's 20..59.
  monkeypatch.setattr(share, "player_timeline", REAL_PLAYER_TIMELINE)
  root = _make_route(tmp_path, [3])
  (root / f"{ROUTE}--3" / "qcamera.mp4").write_bytes(_mp4(_trak(b"vide", [(6000, 0)], 60, delta=9000)))
  _, _, spans, _ = share.build_bundle(f"{ROUTE}--3", 1.0, 3.0, root=str(root), reader=lambda p, stop: synthetic_segment(frames=60))
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 10, 29)]


def test_a_share_whose_player_video_does_not_match_is_refused(tmp_path, monkeypatch):
  monkeypatch.setattr(share, "player_timeline", REAL_PLAYER_TIMELINE)
  root = _make_route(tmp_path, [3])
  (root / f"{ROUTE}--3" / "qcamera.mp4").write_bytes(_mp4(_trak(b"vide", [(3000, 4500)], 54)))
  with pytest.raises(share.ShareError, match="맞추지 못했어요"):
    share.build_bundle(f"{ROUTE}--3", 1.0, 2.0, root=str(root), reader=lambda p, stop: synthetic_segment(frames=60))


def test_the_last_segment_can_be_shared_to_the_end_of_its_audio():
  # Video 0.244..4.244 s, audio (and the player's length) to 4.342 s, no next segment: the UI asks for [0, 4.342).
  times = [0.244 + i / sb.FPS for i in range(80)]
  spans = sb.plan_spans([f"{ROUTE}--3"], f"{ROUTE}--3", 0.0, 4.342132, lambda n: times)
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 0, 79)]
  with pytest.raises(sb.ShareBundleError, match="not on the device"):
    sb.plan_spans([f"{ROUTE}--3"], f"{ROUTE}--3", 0.0, 6.0, lambda n: times)
  # A full last minute whose video starts 0.244 s late ends at 60.244 s: up to 1 s past that still ends there.
  late = [0.244 + i / sb.FPS for i in range(1200)]
  spans = sb.plan_spans([f"{ROUTE}--3"], f"{ROUTE}--3", 20.0, 61.1, lambda n: late)
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 395, 1199)]


def test_a_qcamera_index_whose_camera_frames_go_back_is_refused():
  events = synthetic_segment(frames=60)
  for ev in events:
    if ev.which() == "qRoadEncodeIdx" and ev.qRoadEncodeIdx.segmentId == 30:
      ev.qRoadEncodeIdx.frameId = 1
  with pytest.raises(sb.ShareBundleError, match="restarted"):
    sb.frame_eofs(events)


def test_packing_the_data_stops_when_the_car_turns_on():
  bundle = {"v": 1, "series": {"t": list(range(200_000))}}
  assert json.loads(gzip.decompress(share.encode_bundle(bundle))) == bundle
  with pytest.raises(sb.ShareStopped):
    share.encode_bundle(bundle, lambda: True)


def test_an_old_bz2_rlog_reads_every_joined_stream(tmp_path):
  import bz2
  events = synthetic_segment(frames=60)
  half = len(events) // 2
  path = tmp_path / "rlog.bz2"
  path.write_bytes(bz2.compress(b"".join(ev.to_bytes() for ev in events[:half])) +
                   bz2.compress(b"".join(ev.to_bytes() for ev in events[half:])))
  assert sum(ev.which() == "qRoadEncodeIdx" for ev in share.default_reader(str(path))) == 60


def test_an_original_replaced_by_a_same_size_file_goes_as_the_qcamera(tmp_path, monkeypatch):
  opened = share._open_piece

  def swapped(piece):
    if piece.path.endswith("fcamera.hevc"):
      data = open(piece.path, "rb").read()
      with open(piece.path + ".new", "wb") as f:
        f.write(data)
      os.replace(piece.path + ".new", piece.path)   # same bytes and size, another file
    return opened(piece)

  monkeypatch.setattr(share, "_open_piece", swapped)
  fake = FakeClipServer()
  job, _ = _run_job(tmp_path, fake, start=1.5, end=2.5, original_frames=57, original_skip=3)
  assert job["phase"] == "ready" and job["video"] == "ts", job


def test_reading_the_rlog_goes_a_piece_at_a_time(tmp_path, monkeypatch):
  zstd = pytest.importorskip("zstandard")
  raw = b"".join(ev.to_bytes() for ev in synthetic_segment(frames=60))
  path = tmp_path / "rlog.zst"
  path.write_bytes(zstd.ZstdCompressor().compress(raw))
  events = share.default_reader(str(path))
  assert sum(ev.which() == "qRoadEncodeIdx" for ev in events) == 60
  monkeypatch.setattr(share, "READ_CHUNK", 1000)
  checks = {"n": 0}

  def stop_on_third():
    checks["n"] += 1
    return checks["n"] >= 3

  with pytest.raises(sb.ShareStopped):
    share.default_reader(str(path), stop_on_third)
  assert checks["n"] == 3   # stopped part-way through unpacking, not after it


def test_the_qcamera_goes_when_asked(tmp_path):
  root = _make_route(tmp_path, [3], original_frames=57)
  _, meta, _, _ = share.build_bundle(f"{ROUTE}--3", 1.5, 2.5, root=str(root), original=False,
                                     reader=lambda p, stop: synthetic_segment(frames=60, original_skip=3))
  assert meta["video"] == "ts"


def test_a_restarted_encoder_refuses_the_segment(tmp_path):
  # encoderd restarted inside the segment: its numbers start over while the file keeps both runs
  events = synthetic_segment(frames=60)
  again = _event("qRoadEncodeIdx", T0 + 60 * FRAME_NS + 30_000_000)
  again.qRoadEncodeIdx.segmentId = 5
  again.qRoadEncodeIdx.timestampEof = T0 + 60 * FRAME_NS
  again.qRoadEncodeIdx.frameId = 9999
  events.append(again)
  root = _make_route(tmp_path, [3])
  with pytest.raises(share.ShareError, match="다시 시작"):
    share.build_bundle(f"{ROUTE}--3", 0.5, 2.5, root=str(root), reader=lambda p, stop: events)


def test_build_bundle_refuses_a_range_past_a_short_last_segment(tmp_path):
  root = _make_route(tmp_path, [3])
  with pytest.raises(share.ShareError, match="다음 구간"):
    share.build_bundle(f"{ROUTE}--3", 1.0, 5.0, root=str(root), reader=lambda p, stop: synthetic_segment(frames=60))


def test_build_bundle_stops_while_reading_when_the_car_turns_on(tmp_path):
  root = _make_route(tmp_path, [3])
  checks = {"n": 0}

  def onroad():
    checks["n"] += 1
    return checks["n"] > 1

  with pytest.raises(share.ShareError, match="주행이 시작돼서"):
    share.build_bundle(f"{ROUTE}--3", 0.5, 2.5, root=str(root), reader=lambda p, stop: synthetic_segment(frames=60),
                       should_stop=onroad)


def test_video_frames_follow_the_logs_order_not_the_encoder_number(tmp_path):
  # loggerd drops packets before the first keyframe from the file and the log alike, without renumbering:
  # here the log's first frame is segmentId 4, which is the video's frame 0.
  events = [ev for ev in synthetic_segment(frames=60)
            if not (ev.which() == "qRoadEncodeIdx" and ev.qRoadEncodeIdx.segmentId < 4)]
  root = _make_route(tmp_path, [3])
  data, meta, spans, _ = share.build_bundle(f"{ROUTE}--3", 0.0, 1.0, root=str(root), reader=lambda p, stop: events)
  bundle = json.loads(gzip.decompress(data))
  assert spans == [sb.SegmentSpan(f"{ROUTE}--3", 0, 19)]
  eof4 = T0 + 4 * FRAME_NS + 3_000_000
  assert bundle["series"]["angle"][0] == pytest.approx((eof4 - T0) // 10_000_000)  # video frame 0 = camera frame 4


def test_build_bundle_needs_the_video(tmp_path):
  root = _make_route(tmp_path, [3])
  os.remove(root / f"{ROUTE}--3" / "qcamera.ts")
  with pytest.raises(share.ShareError, match="영상"):
    share.build_bundle(f"{ROUTE}--3", 0.5, 2.5, root=str(root), reader=lambda p, stop: synthetic_segment())


def test_safe_link_only_takes_plain_https():
  assert share.safe_link("https://clip.hyuklee.cc/AbCdEf1234") == "https://clip.hyuklee.cc/AbCdEf1234"
  for bad in ("javascript:alert(1)", "http://clip.hyuklee.cc/AbCdEf1234", "https://x/<script>", "", None,
              "https://clip.hyuklee.cc/a?b=1", "https://a@b/c"):
    assert share.safe_link(bad) == ""


def test_device_hash_hides_the_dongle_id():
  class P:
    def get(self, key):
      return b"3e07889d79b48064" if key == "DongleId" else None
  value = share.device_hash(P())
  assert len(value) == 20 and "3e07889d" not in value and value == share.device_hash(P())


class FakeClipServer:
  """The clip server's upload API, recording what the comma sent."""

  IDS = (("AbCdEf1234", "dk"), ("ZyXwVu9876", "dk2"))

  def __init__(self, status_after=1, fail=None, source_delay=0.0, delete_status=200, refuse_original=None):
    self.refuse_original = refuse_original   # "source": 400 on an HEVC piece; "status": the cut fails
    self.creates = []
    self.source_delay = source_delay
    self.delete_status = delete_status
    self.calls = []
    self.created = None
    self.data = None
    self.sources = {}
    self.source_headers = {}
    self.deleted = []
    self.status_after = status_after
    self.fail = fail or {}
    self.polls = 0

  def app(self):
    app = web.Application(client_max_size=64 * 1024 ** 2)
    app.router.add_post("/clip/api/v1/clips", self.create)
    app.router.add_put("/clip/api/v1/clips/{id}/data", self.put_data)
    app.router.add_put("/clip/api/v1/clips/{id}/source/{n}", self.put_source)
    app.router.add_post("/clip/api/v1/clips/{id}/finish", self.finish)
    app.router.add_get("/clip/api/v1/clips/{id}/status", self.status)
    app.router.add_post("/clip/api/v1/clips/{id}/delete", self.delete)
    return app

  def _auth(self, request):
    assert request.headers.get("Authorization") == "Bearer tok"

  async def create(self, request):
    self.calls.append("create")
    self.created = await request.json()
    self.creates.append(self.created)
    if "create" in self.fail:
      return web.json_response({"ok": False, "error": "busy"}, status=self.fail["create"])
    clip_id, key = self.IDS[min(len(self.creates), len(self.IDS)) - 1]
    return web.json_response({"ok": True, "id": clip_id, "token": "tok", "deleteKey": key, "url": f"https://clip.hyuklee.cc/{clip_id}"})

  async def put_data(self, request):
    self._auth(request)
    self.calls.append("data")
    self.data = await request.read()
    if "data" in self.fail:
      return web.json_response({"ok": False, "error": "nope"}, status=self.fail["data"])
    return web.json_response({"ok": True})

  async def put_source(self, request):
    self._auth(request)
    n = request.match_info["n"]
    self.calls.append(f"source{n}")
    self.source_headers[n] = dict(request.headers)
    self.sources[n] = await request.read()
    await asyncio.sleep(self.source_delay)  # a slow mobile upload
    if self.refuse_original == "source" and self.created.get("video") == "hevc":
      return web.json_response({"ok": False, "error": "not an HEVC stream"}, status=400)
    return web.json_response({"ok": True})

  async def finish(self, request):
    self._auth(request)
    self.calls.append("finish")
    return web.json_response({"ok": True, "state": "processing"})

  async def status(self, request):
    self._auth(request)
    self.polls += 1
    if self.refuse_original == "status" and self.created.get("video") == "hevc":
      return web.json_response({"ok": True, "state": "failed", "error": "a source does not match its log"})
    return web.json_response({"ok": True, "state": "ready" if self.polls >= self.status_after else "processing"})

  async def delete(self, request):
    self.deleted.append(request.headers.get("X-Delete-Key"))
    if self.delete_status == 200:
      return web.json_response({"ok": True, "deleted": request.match_info["id"]})
    if self.delete_status == "gone":
      return web.json_response({"ok": False, "gone": True}, status=404)
    return web.json_response({"ok": False}, status=self.delete_status)


def _run_job(tmp_path, fake, onroad=lambda: False, start=0.5, end=2.5, original_frames=0, original_skip=0):
  root = _make_route(tmp_path, [3], original_frames=original_frames)
  shares_path = str(tmp_path / "state" / "clip_shares.json")
  job = {"segment": f"{ROUTE}--3", "start": start, "end": end, "title": "퇴근길", "note": "핸들이 늦어요", "device": "d" * 20}

  async def main():
    runner = web.AppRunner(fake.app())
    await runner.setup()
    site = web.TCPSite(runner, "127.0.0.1", 0)
    await site.start()
    port = site._server.sockets[0].getsockname()[1]
    try:
      await share.run_share(job, root=str(root), server=f"http://127.0.0.1:{port}/clip",
                            reader=lambda p, stop: synthetic_segment(frames=60, original_skip=original_skip), onroad=onroad,
                            shares_path=shares_path, poll_interval=0.01)
    finally:
      await runner.cleanup()

  asyncio.run(main())
  return job, shares_path


def test_share_job_uploads_data_and_video_then_keeps_the_link(tmp_path):
  fake = FakeClipServer(status_after=2)
  job, shares_path = _run_job(tmp_path, fake)
  assert job["phase"] == "ready" and job["url"] == "https://clip.hyuklee.cc/AbCdEf1234", job
  assert fake.calls == ["create", "data", "source0", "finish"]
  assert fake.created["sources"] == [{"first": 10, "last": 49, "total": 60}] and fake.created["video"] == "ts"
  assert fake.created["title"] == "퇴근길" and fake.created["note"] == "핸들이 늦어요" and fake.created["car"] == "CHEVROLET_TRAVERSE"
  assert fake.created["device"] == "d" * 20 and fake.created["route"] == ROUTE
  data = json.loads(gzip.decompress(fake.data))
  assert data["frames"] == 40 and data["v"] == 1
  assert fake.sources["0"][:1] == b"\x47"
  saved = share.load_shares(shares_path)
  assert [s["id"] for s in saved] == ["AbCdEf1234"] and saved[0]["deleteKey"] == "dk"
  assert "deleteKey" not in share.public_share(saved[0])
  assert oct(os.stat(shares_path).st_mode & 0o777) == "0o600"


def test_share_job_streams_the_original_with_its_length(tmp_path, monkeypatch):
  monkeypatch.setattr(share, "UPLOAD_CHUNK", 1000)   # several reads per piece
  fake = FakeClipServer()
  job, shares_path = _run_job(tmp_path, fake, start=1.5, end=2.5, original_frames=57, original_skip=3)
  assert job["phase"] == "ready" and job["video"] == "hevc", job
  assert fake.created["video"] == "hevc" and fake.created["sources"] == [{"first": 7, "last": 26, "total": 27}]
  expected = HEADER + b"".join(packet_bytes(i) for i in range(20, 47))
  assert fake.sources["0"] == expected
  headers = fake.source_headers["0"]
  assert headers.get("Content-Length") == str(len(expected)) and "Transfer-Encoding" not in headers
  assert share.load_shares(shares_path)[0]["video"] == "hevc"


@pytest.mark.parametrize("refuse", ["source", "status"])
def test_an_original_the_server_refuses_goes_again_as_the_qcamera(tmp_path, refuse):
  fake = FakeClipServer(refuse_original=refuse)
  job, shares_path = _run_job(tmp_path, fake, start=1.5, end=2.5, original_frames=57, original_skip=3)
  assert job["phase"] == "ready" and job["video"] == "ts" and job["url"].endswith("ZyXwVu9876"), job
  assert [c["video"] for c in fake.creates] == ["hevc", "ts"]
  assert fake.creates[1]["sources"] == [{"first": 30, "last": 49, "total": 60}]
  assert fake.deleted == ["dk"]              # the refused clip is removed from the server first
  assert fake.sources["0"][:1] == b"\x47"    # and the qcamera went the second time
  assert [(s["id"], s["video"]) for s in share.load_shares(shares_path)] == [("ZyXwVu9876", "ts")]


def test_an_original_that_changes_before_it_is_sent_goes_as_the_qcamera(tmp_path, monkeypatch):
  opened = share._open_piece

  def grown(piece):
    if piece.path.endswith("fcamera.hevc"):
      with open(piece.path, "ab") as f:
        f.write(b"\x00")
    return opened(piece)

  monkeypatch.setattr(share, "_open_piece", grown)
  fake = FakeClipServer()
  job, _ = _run_job(tmp_path, fake, start=1.5, end=2.5, original_frames=57, original_skip=3)
  assert job["phase"] == "ready" and job["video"] == "ts", job
  assert [c["video"] for c in fake.creates] == ["hevc", "ts"] and fake.deleted == ["dk"]


def test_a_qcamera_that_cannot_be_read_fails_plainly(tmp_path, monkeypatch):
  def broken(piece):
    raise share.VideoReadError("gone")

  monkeypatch.setattr(share, "_open_piece", broken)
  fake = FakeClipServer()
  job, shares_path = _run_job(tmp_path, fake)
  assert job["phase"] == "failed" and "영상 파일" in job["error"], job
  assert len(fake.creates) == 1 and fake.deleted == ["dk"] and share.load_shares(shares_path) == []


def test_a_chunk_read_as_the_car_turns_on_is_not_sent(tmp_path):
  path = tmp_path / "qcamera.ts"
  path.write_bytes(bytes(100))
  piece = share.SourcePiece(str(path), ((0, 100),), 0, 0, 1, 100)
  checks = {"n": 0}

  def check():   # off before the read, on by the time it returns
    checks["n"] += 1
    if checks["n"] > 2:
      raise share.ShareError(share.STOPPED_MESSAGE)

  async def main():
    sent = []
    with pytest.raises(share.ShareError):
      async for chunk in share._piece_body(piece, check, lambda size: None):
        sent.append(chunk)
    return sent

  assert asyncio.run(main()) == []


def test_a_step_that_ends_as_the_car_turns_on_does_not_go_on(tmp_path):
  fake = FakeClipServer()
  state = {"reads": 0}

  def onroad():   # off for the first checks, then on: the data PUT is the last thing sent
    state["reads"] += 1
    return "data" in fake.calls

  job, _ = _run_job(tmp_path, fake, onroad=onroad)
  assert job["phase"] == "failed" and "주행이 시작돼서" in job["error"]
  assert "source0" not in fake.calls and "finish" not in fake.calls


def test_guard_checks_the_car_before_taking_a_result():
  async def quick():
    return "done"

  with pytest.raises(share.ShareError, match="주행이 시작돼서"):
    asyncio.run(share._guard(quick(), lambda: True))


def test_share_job_stops_mid_upload_when_the_car_turns_on_and_drops_the_half_made_clip(tmp_path, monkeypatch):
  monkeypatch.setattr(share, "ONROAD_POLL_S", 0.02)
  fake = FakeClipServer(source_delay=2.0)
  # Offroad while reading; the car turns on while the video is still going up.
  job, shares_path = _run_job(tmp_path, fake, onroad=lambda: "source0" in fake.calls)
  assert job["phase"] == "failed" and "주행이 시작돼서" in job["error"]
  assert "finish" not in fake.calls
  assert fake.deleted == ["dk"]
  assert share.load_shares(shares_path) == []


def test_a_failed_share_keeps_its_delete_key_until_the_server_drops_it(tmp_path):
  fake = FakeClipServer(fail={"data": 500}, delete_status=503)
  job, shares_path = _run_job(tmp_path, fake)
  assert job["phase"] == "failed"
  assert fake.deleted == ["dk"]
  saved = share.load_shares(shares_path)
  assert [(s["id"], s["deleteKey"], s["state"]) for s in saved] == [("AbCdEf1234", "dk", "failed")]
  assert share.public_share(saved[0])["state"] == "failed"


def test_a_404_that_does_not_say_gone_keeps_the_key(tmp_path):
  fake = FakeClipServer(fail={"data": 500}, delete_status=404)   # a proxy's 404, not the clip server's answer
  job, shares_path = _run_job(tmp_path, fake)
  assert [s["state"] for s in share.load_shares(shares_path)] == ["failed"]


def test_a_clip_the_server_says_is_gone_is_forgotten(tmp_path):
  fake = FakeClipServer(fail={"data": 500}, delete_status="gone")
  job, shares_path = _run_job(tmp_path, fake)
  assert share.load_shares(shares_path) == []


def test_every_delete_key_is_kept(tmp_path):
  path = str(tmp_path / "clip_shares.json")
  for i in range(150):
    share.add_share({"id": f"Clip{i:06d}", "deleteKey": f"k{i}"}, path)
  assert len(share.load_shares(path)) == 150


def test_unknown_ignition_counts_as_on(tmp_path):
  class Files:
    """Params as files, the way the comma keeps them."""
    def __init__(self, root, **raw):
      self.root = root
      for key, value in raw.items():
        (root / key).write_bytes(value)

    def get_param_path(self, key=""):
      return str(self.root / key)

  for n, (raw, want) in enumerate([
    ({"IsOffroad": b"1", "IsOnroad": b"0"}, False),
    ({"IsOffroad": b"1", "IsOnroad": b"1"}, True),
    ({"IsOffroad": b"1"}, True),                       # IsOnroad missing
    ({"IsOffroad": b"1", "IsOnroad": b"x"}, True),     # malformed: get_bool would read it as off
    ({"IsOffroad": b"1", "IsOnroad": b""}, True),
    ({"IsOffroad": b"1 ", "IsOnroad": b"0"}, True),
  ]):
    folder = tmp_path / f"p{n}"
    folder.mkdir()
    assert share.is_onroad(Files(folder, **raw)) is want, raw

  class Saved:
    """Params.get: True/False for a written bool, None for a missing one (get_bool would say False)."""
    def __init__(self, **values):
      self.values = values

    def get(self, key):
      return self.values.get(key)

  class Broken:
    def get(self, key):
      raise OSError("params")

  assert share.is_onroad(Broken()) is True
  assert share.is_onroad(Saved()) is True                                   # neither written yet
  assert share.is_onroad(Saved(IsOffroad=True)) is True                     # IsOnroad missing: not sure
  assert share.is_onroad(Saved(IsOnroad=False)) is True                     # IsOffroad missing
  assert share.is_onroad(Saved(IsOffroad=True, IsOnroad=True)) is True
  assert share.is_onroad(Saved(IsOffroad=False, IsOnroad=False)) is True
  assert share.is_onroad(Saved(IsOffroad=True, IsOnroad=False)) is False    # both say off


@pytest.mark.parametrize("headers,ok", [
  ({"Content-Type": "application/json", "Origin": "http://comma.local:7000"}, True),
  ({"Content-Type": "application/json"}, True),
  ({"Content-Type": "text/plain", "Origin": "http://comma.local:7000"}, False),
  ({"Content-Type": "application/json", "Origin": "https://evil.example"}, False),
  ({"Content-Type": "application/json", "Sec-Fetch-Site": "cross-site"}, False),
])
def test_share_routes_only_take_carrot_webs_own_requests(headers, ok):
  from aiohttp.test_utils import make_mocked_request
  request = make_mocked_request("POST", "/api/dashcam/share/start", headers={"Host": "comma.local:7000", **headers})
  if ok:
    share._same_origin_json(request)
  else:
    with pytest.raises(web.HTTPForbidden):
      share._same_origin_json(request)


def test_share_job_reports_a_busy_server(tmp_path):
  fake = FakeClipServer(fail={"create": 429})
  job, shares_path = _run_job(tmp_path, fake)
  assert job["phase"] == "failed" and "너무 많아요" in job["error"]
  assert share.load_shares(shares_path) == []


def test_a_banned_device_is_told_so():
  assert "관리자가" in share._server_message(403, {"ok": False, "error": "this device is banned"})
  assert "(403)" in share._server_message(403, {"ok": False, "error": "something else"})


def test_share_job_refuses_a_bad_range_before_any_upload(tmp_path):
  fake = FakeClipServer()
  job, _ = _run_job(tmp_path, fake, start=1.0, end=5.0)   # the segment's video ends at 3 s, and no next one
  assert job["phase"] == "failed" and "다음 구간" in job["error"]
  assert fake.calls == []
