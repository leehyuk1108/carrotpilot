"""PhoneMediaRelay: the phone bridge's music frames over Bluetooth into the phone media file the HUD and Carrot Web read.

The frames are the phone bridge's own NavdyFrameCodec output (fixtures/phone_bridge_frames.json, as test_phone_hud).
"""
import base64
import hashlib
import json
import sys
from pathlib import Path

import pytest

from openpilot.selfdrive.carrot import phone_media_store
from openpilot.selfdrive.navdy.phone_hud import PhoneHud
from openpilot.selfdrive.navdy.phone_media_relay import ART_FIELD, HEARTBEAT, PhoneMediaRelay, parse_track
from openpilot.selfdrive.navdy.phone_protocol import FrameReader, parse_event

FIXTURE = json.loads((Path(__file__).parent / 'fixtures' / 'phone_bridge_frames.json').read_text())
FRAMES = {name: bytes.fromhex(value) for name, value in FIXTURE['phoneFrames'].items()}
JPEG = b'\xff\xd8\xff\xe0' + bytes(range(256)) * 40


def hud_reader(*paths):
  """The external HUD's reader; the cluster modules import each other by bare name (their tests do the same)."""
  cluster = str(Path(__file__).resolve().parents[2] / 'carrot' / 'cluster')
  if cluster not in sys.path:
    sys.path.insert(0, cluster)
  from cluster_phone_media import PhoneMediaReader
  return PhoneMediaReader(paths=paths)


def events(frame):
  return [parse_event(body) for body in FrameReader().feed(frame)]


def payloads(name):
  return [event.extensions[144] for event in events(FRAMES[name])]


def with_art(payload, art=JPEG):
  out = bytearray(payload)
  tag = (ART_FIELD << 3) | 2
  for value in (tag, len(art)):
    while value > 0x7F:
      out.append((value & 0x7F) | 0x80)
      value >>= 7
    out.append(value)
  return bytes(out + art)


class Clock:
  def __init__(self, t=100.0):
    self.t = t

  def __call__(self):
    return self.t


def relay():
  clock, writes = Clock(), []
  return PhoneMediaRelay(store=writes.append, monotonic=clock, wall=lambda: 1_790_000_000 + clock.t), clock, writes


def test_a_playing_frame_reads_like_the_network_senders_report():
  assert parse_track(payloads('music_playing')[0]) == {
    'title': 'Song A', 'artist': 'Artist', 'package': 'com.spotify.music', 'isPlaying': True,
    'durationMs': 200000, 'positionMs': 1000}


def test_the_session_end_frame_is_an_empty_report_and_playback_none_is_ignored():
  assert parse_track(payloads('music_empty')[0]) == {
    'title': '', 'artist': '', 'package': '', 'isPlaying': False, 'durationMs': 0, 'positionMs': 0}
  assert parse_track(bytes([0x08, 0x01, 0x1a, 0x01, 0x41])) is None   # PLAYBACK_NONE, as the HUD ignores it
  assert parse_track(b'\xff') is None


def test_the_album_picture_comes_with_its_hash_and_bad_ones_are_left_out():
  track = parse_track(with_art(payloads('music_playing')[0]))
  assert base64.b64decode(track['artBase64']) == JPEG
  assert track['artHash'] == hashlib.sha1(JPEG).hexdigest()
  assert (track['artMime'], track['artSource']) == ('image/jpeg', 'bluetooth')
  assert 'artBase64' not in parse_track(with_art(payloads('music_playing')[0], b'GIF89a not a jpeg'))
  assert 'artBase64' not in parse_track(with_art(payloads('music_empty')[0])), 'no picture without a track'


def test_a_new_track_is_written_at_once_and_a_playing_one_every_heartbeat_with_its_position_moved_on():
  media, clock, writes = relay()
  media.tick()
  assert writes == []
  media.accept(payloads('music_playing')[0])
  media.tick()
  assert len(writes) == 1 and writes[0]['positionMs'] == 1000 and writes[0]['updatedAtMs'] == 1_790_000_100_000
  clock.t += HEARTBEAT - 0.1
  media.tick()
  assert len(writes) == 1
  clock.t += 0.1
  media.tick()
  assert len(writes) == 2 and writes[1]['positionMs'] == 1000 + int(HEARTBEAT * 1000)
  clock.t += 1000
  media.tick()
  assert writes[2]['positionMs'] == 200000, 'never past the end of the track'


def test_a_paused_track_is_written_once_and_a_dropped_link_stops_the_writes():
  media, clock, writes = relay()
  pause, nxt = payloads('music_next_paused')   # the bridge pauses the old track, then names the next one
  media.accept(pause)
  media.accept(nxt)
  media.tick()
  assert [w['title'] for w in writes] == ['Song B'] and writes[0]['isPlaying'] is False
  clock.t += 60
  media.tick()
  assert len(writes) == 1
  media.accept(payloads('music_playing')[0])
  media.link_changed(False)
  media.tick()
  assert len(writes) == 1


def test_a_failed_write_is_tried_again_at_the_next_heartbeat():
  clock, calls = Clock(), []
  def store(body):
    calls.append(body)
    if len(calls) == 1:
      raise OSError('read-only')
  media = PhoneMediaRelay(store=store, monotonic=clock, wall=clock)
  media.accept(payloads('music_playing')[0])
  media.tick()
  clock.t += HEARTBEAT
  media.tick()
  assert len(calls) == 2


def test_phone_hud_hands_music_frames_to_its_relay_and_ticks_it():
  media, clock, writes = relay()
  hud = PhoneHud(media=media)
  hud.link_changed(True)
  for event in events(FRAMES['music_playing']):
    hud.receive(event)
  assert hud.ack({})['music'] == {'playing': True}, 'the ACK keeps its playing flag'
  hud.tick()
  assert writes[0]['title'] == 'Song A'
  hud.link_changed(False)
  clock.t += 60
  hud.tick()
  assert len(writes) == 1
  PhoneHud().tick()   # without a relay, nothing to do


@pytest.fixture
def media_files(tmp_path, monkeypatch):
  primary, fallback = tmp_path / 'sidecar' / 'phone_media.json', tmp_path / 'fallback.json'
  monkeypatch.setattr(phone_media_store, 'PHONE_MEDIA_PATH', str(primary))
  monkeypatch.setattr(phone_media_store, 'PHONE_MEDIA_FALLBACK_PATH', str(fallback))
  return primary, fallback


def test_the_hud_reads_what_the_relay_stored_with_the_picture_kept_from_the_network(media_files):
  primary, fallback = media_files
  art = base64.b64encode(JPEG).decode('ascii')
  phone_media_store.store_phone_media({'title': 'Song A', 'artist': 'Artist', 'package': 'com.spotify.music',
                                       'isPlaying': True, 'artBase64': art, 'artSource': 'tmapbridge'})
  clock = Clock()
  media = PhoneMediaRelay(monotonic=clock)   # the real store
  media.accept(payloads('music_playing')[0])   # an older bridge: no picture in the frame
  media.tick()
  stored = json.loads(primary.read_text())
  assert stored['artBase64'] == art and stored['artStatus'] == 'preserved' and stored['artSource'] == 'tmapbridge'
  info = hud_reader(primary, fallback).read()
  assert (info.title, info.artist, info.is_playing, info.art_base64) == ('Song A', 'Artist', True, art)
  assert not list(primary.parent.glob('*.tmp')), 'the temporary file is renamed into place'

  media.accept(with_art(payloads('music_next_paused')[1]))   # another track, with its own picture over Bluetooth
  media.tick()
  stored = json.loads(primary.read_text())
  assert stored['title'] == 'Song B' and stored['artSource'] == 'bluetooth' and stored['artStatus'] == 'ok'
  media.accept(payloads('music_empty')[0])
  media.tick()
  assert hud_reader(primary, fallback).read() is None, 'the session end clears the card'
