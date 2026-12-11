"""The phone's now-playing track from the Bluetooth phone link into the comma's phone media file.

The phone's Wayon Navdy Bridge sends the HUD a MusicTrackInfo frame (type 44, extension 144) whenever the track, its
playing state or its length changes, and again on every new link. Until the Navdy HUD broke that only reached the
Navdy; in phone direct mode the comma is the HUD, so this keeps what the frame says in the same file Carrot Web's
POST /phone/media writes (carrot/phone_media_store.py). The external HUD's music card and Carrot Web's pretty mode
then show it without the phone being on the comma's network.

The bridge sends a playing track once, not every few seconds like the network senders, so while it plays this writes
it again every HEARTBEAT seconds with the position moved on by the time since the frame. Pretty mode hides a playing
track after 30 s without news, the HUD any track after 15 min. Once the link drops nothing more is written.

Bridges with the album-art hook (navdy hud_patches/phone-music-art-*) add the track's picture to the same frame as a
JPEG in field ART_FIELD; a frame without it keeps the picture stored for the same track (store_phone_media).
"""
from __future__ import annotations

import base64
import hashlib
import threading
import time

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navdy.phone_protocol import ProtocolError, fields

# MusicTrackInfo fields the phone bridge writes (NavdyFrameCodec.music)
STATE, TITLE, ARTIST, DURATION, POSITION, TRACK_ID = 1, 3, 4, 6, 7, 15
ART_FIELD = 901          # JPEG bytes of the album picture (not a Navdy field; the Navdy HUD skips unknown fields)
PLAYBACK_NONE, PLAYBACK_PLAYING = 1, 5
HEARTBEAT = 5.0
ART_MAX_BYTES = 384 * 1024   # base64 of this stays under the store's 512 Ki character limit
ART_SOURCE = 'bluetooth'


def _text(value) -> str:
  if not isinstance(value, bytes):
    return ''
  return value.decode('utf-8', 'replace').strip()


def _count(value) -> int:
  return value if isinstance(value, int) and value > 0 else 0


def parse_track(payload: bytes) -> dict | None:
  """The store body for one MusicTrackInfo payload, without the clock fields. None for a PLAYBACK_NONE update (the
  HUD ignores those too) and for a payload that is not a protobuf message."""
  try:
    values = {}
    for field, _wire, value in fields(payload):
      values[field] = value
  except ProtocolError:
    return None
  state = values.get(STATE)
  if not isinstance(state, int) or state == PLAYBACK_NONE:
    return None
  track_id = _text(values.get(TRACK_ID))
  package = track_id.split('|', 1)[0] if '|' in track_id else ''   # trackId is "package|title|artist"
  track = {'title': _text(values.get(TITLE)), 'artist': _text(values.get(ARTIST)), 'package': package,
           'isPlaying': state == PLAYBACK_PLAYING, 'durationMs': _count(values.get(DURATION)),
           'positionMs': _count(values.get(POSITION))}
  art = values.get(ART_FIELD)
  if track['title'] and isinstance(art, bytes) and art.startswith(b'\xff\xd8\xff') and len(art) <= ART_MAX_BYTES:
    track.update(artBase64=base64.b64encode(art).decode('ascii'), artMime='image/jpeg',
                 artHash=hashlib.sha1(art).hexdigest(), artSource=ART_SOURCE)
  return track


class PhoneMediaRelay:
  """accept() takes each music payload on the link thread; tick(), called from the same loop, does the writing."""
  def __init__(self, store=None, monotonic=time.monotonic, wall=time.time):  # noqa: TID251 -- epoch ms for the file
    if store is None:
      from openpilot.selfdrive.carrot.phone_media_store import store_phone_media
      store = store_phone_media
    self.store = store
    self.monotonic = monotonic
    self.wall = wall
    self.lock = threading.Lock()
    self.track = None
    self.received = 0.0
    self.pending = False
    self.written = None
    self.failed = False

  def accept(self, payload: bytes):
    track = parse_track(payload)
    if track is None:
      return
    with self.lock:
      self.track, self.received, self.pending = track, self.monotonic(), True

  def link_changed(self, connected: bool):
    if not connected:
      with self.lock:
        self.track, self.pending = None, False

  def tick(self):
    with self.lock:
      if self.track is None:
        return
      now = self.monotonic()
      playing = self.track['isPlaying']
      if not self.pending and not (playing and (self.written is None or now - self.written >= HEARTBEAT)):
        return
      body = dict(self.track)
      if playing:
        position = body['positionMs'] + max(0, int((now - self.received) * 1000))
        body['positionMs'] = min(position, body['durationMs']) if body['durationMs'] else position
      body['updatedAtMs'] = int(self.wall() * 1000)
      self.pending, self.written = False, now
    try:
      self.store(body)
      self.failed = False
    except Exception:
      if not self.failed:   # once per run of failures; the next heartbeat tries again
        cloudlog.exception('navdy phone media write failed')
      self.failed = True
