"""The Navdy HUD's side of the phone link, on the comma (the HUD broke on 2026-12-09).

The HUD turned the phone's frames into the feedback it returned in every ACK to the comma's display frames. PhoneHud
keeps the same state from the same frames and answers PhoneTransport.exchange with the same ACK keys, so bridge.py,
navigation.py, model_navigation.py and every consumer behind them see what they saw with the HUD.
Each part names the HUD class (hud_patches/vNNN-*/) it follows.
"""
from __future__ import annotations

import hashlib
import json
import math
import re
import secrets
import threading
import time
import uuid

from openpilot.selfdrive.navdy.phone_protocol import (TYPE_MUSIC, TYPE_NOTIFICATION, ProtocolError, encode_notification,
                                                      fields)

INT_MAX = 2**31 - 1
SAFE_MAX = 9007199254740991


class Invalid(ValueError):
  pass


def strict_json(text: str, max_depth: int = 32):
  """Parse like the HUD's Jackson validation: one object, no duplicate keys, no NaN/Infinity, nesting at most 32."""
  def pairs(items):
    keys = [key for key, _ in items]
    if len(keys) != len(set(keys)):
      raise Invalid('duplicate key')
    return dict(items)

  def constant(_name):
    raise Invalid('non-finite number')

  def finite(number):
    value = float(number)
    if not math.isfinite(value):   # 1e999 parses to inf without passing through parse_constant
      raise Invalid('non-finite number')
    return value

  try:
    value = json.loads(text, object_pairs_hook=pairs, parse_constant=constant, parse_float=finite)
  except RecursionError as error:
    raise Invalid('nesting limit') from error
  except ValueError as error:
    raise Invalid('invalid json') from error
  if not isinstance(value, dict):
    raise Invalid('object required')
  if depth(value) > max_depth:   # a hair stricter than Jackson's token depth; the comma's reader stops at 32 too
    raise Invalid('nesting limit')
  return value


def depth(value) -> int:
  """Container levels of a parsed value (a scalar is 0), like NavigationFeedbackState.depth."""
  stack, deepest = [(value, 1)], 0
  while stack:
    item, level = stack.pop()
    if isinstance(item, dict):
      deepest = max(deepest, level)
      stack.extend((child, level + 1) for child in item.values())
    elif isinstance(item, list):
      deepest = max(deepest, level)
      stack.extend((child, level + 1) for child in item)
  return deepest


def boolean(obj: dict, name: str) -> bool:
  value = obj.get(name, Invalid) if isinstance(obj, dict) else Invalid
  if type(value) is not bool:
    raise Invalid(f'{name}: boolean required')
  return value


def integer(obj: dict, name: str, low: int, high: int) -> int:
  value = obj.get(name, Invalid) if isinstance(obj, dict) else Invalid
  if type(value) is not int or not low <= value <= high:
    raise Invalid(f'{name}: integer required')
  return value


class _Snapshot:
  __slots__ = ('payload', 'sequence', 'captured', 'lifetime')

  def __init__(self, payload, sequence, captured, lifetime):
    self.payload, self.sequence, self.captured, self.lifetime = payload, sequence, captured, lifetime


class GuidanceState:
  """NavigationFeedbackState (v194-lane-feedback): the phone's guidance JSON passed through with the HUD's session,
  sequence, age and lifetime; TMAP's lane keys split off into laneFeedback with their own sequence. Times in ms."""
  MAX_BYTES = 16384
  LANE_KEYS = ('laneExport', 'lane', 'aheadLanes')
  MAX_AGE_MS = 4000
  LANE_DEPTH = 8
  SIGNAL_AGE_MS = 2500

  def __init__(self):
    self.session = str(uuid.uuid4())
    self.sequence = 0
    self.snapshot = None
    self.last_payload = None
    self.signal_phase = None
    self.signal_progress_at = 0
    self.signal_observed_at = -1
    self.signal_received_at = 0
    self.signal_initial_age = 0
    self.lane_sequence = 0
    self.lane_snapshot = None
    self.last_lanes = None

  def accept(self, payload, now: int, wall_now: int):
    try:
      if (now < 0 or wall_now <= 0 or not isinstance(payload, str) or len(payload.encode('utf-8')) > self.MAX_BYTES
          or '\n' in payload or '\r' in payload):
        raise Invalid('invalid payload size or framing')
      root = strict_json(payload)
      lanes = {key: root[key] for key in self.LANE_KEYS if key in root} or None
      guidance = {key: value for key, value in root.items() if key not in self.LANE_KEYS}
      active = boolean(root, 'active')
      for name in ('primaryType', 'primaryDistanceMeters', 'secondaryType', 'secondaryDistanceMeters',
                   'remainingDistanceMeters', 'remainingTimeSeconds'):
        if active or name in root:
          integer(root, name, 0, INT_MAX)
      if (active or 'roadName' in root) and not isinstance(root.get('roadName'), str):
        raise Invalid('roadName must be a string')
      text = json.dumps(guidance, ensure_ascii=False, separators=(',', ':'))
      if text == self.last_payload:
        self.accept_lanes(lanes, active, now)
        return
      lifetime = self.MAX_AGE_MS
      signal = root.get('trafficSignal')
      if active and signal is not None:
        if not isinstance(signal, dict):
          raise Invalid('trafficSignal must be an object')
        if boolean(signal, 'visible'):
          red, left, green = boolean(signal, 'red'), boolean(signal, 'left'), boolean(signal, 'green')
          seconds = integer(signal, 'remainingSeconds', 1, INT_MAX)
          observed = integer(signal, 'observedAtMs', 1, SAFE_MAX)
          if not (red or left or green) or observed - wall_now > 2000:
            raise Invalid('invalid signal or future timestamp')
          initial_age = max(0, wall_now - observed)
          if observed == self.signal_observed_at:
            if now < self.signal_received_at:
              raise Invalid('clock reversed')
            initial_age = max(initial_age, self.signal_initial_age + now - self.signal_received_at)
          self.signal_observed_at = observed
          self.signal_initial_age = initial_age
          self.signal_received_at = now
          phase = f'{red}:{left}:{green}:{seconds}'
          if phase != self.signal_phase:
            self.signal_progress_at = now
          self.signal_phase = phase
          if now < self.signal_progress_at:
            raise Invalid('clock reversed')
          lifetime = min(self.SIGNAL_AGE_MS - initial_age, self.SIGNAL_AGE_MS - (now - self.signal_progress_at))
        else:
          self._reset_signal()
      else:
        self._reset_signal()
      if self.sequence == SAFE_MAX:
        raise Invalid('sequence exhausted')
      self.last_payload = text
      self.sequence += 1
      self.snapshot = _Snapshot(guidance, self.sequence, now, lifetime)
      self.accept_lanes(lanes, active, now)
    except (Invalid, TypeError, ValueError, AttributeError):
      # Malformed input clears the relay only. The same lanes afterwards are new.
      self.snapshot = None
      self.lane_snapshot = None
      self.last_lanes = None

  def accept_lanes(self, lanes, active, now):
    text = None
    if lanes is not None and depth(lanes) <= self.LANE_DEPTH:
      lanes = {**lanes, 'active': active}
      try:
        text = json.dumps(lanes, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
      except ValueError:
        text = None
    if text is None:
      self.lane_snapshot = None
      self.last_lanes = None
      return
    if text == self.last_lanes:
      return
    if self.lane_sequence == SAFE_MAX:
      self.lane_snapshot = None
      return
    self.last_lanes = text
    self.lane_sequence += 1
    self.lane_snapshot = _Snapshot(lanes, self.lane_sequence, now, self.MAX_AGE_MS)

  def _reset_signal(self):
    self.signal_phase = None
    self.signal_observed_at = -1

  def feedback(self, now: int):
    snapshot = self.snapshot
    if snapshot is None:
      return None
    age = now - snapshot.captured
    if age < 0 or age > snapshot.lifetime:
      self.snapshot = None
      return None
    return {'version': 1, 'session': self.session, 'sequence': snapshot.sequence, 'ageMs': age,
            'validForMs': min(self.MAX_AGE_MS, snapshot.lifetime) - age, 'guidance': snapshot.payload}

  def lane_feedback(self, now: int):
    snapshot = self.lane_snapshot
    if snapshot is None:
      return None
    age = now - snapshot.captured
    if age < 0 or age > snapshot.lifetime:
      self.lane_snapshot = None
      return None
    return {'version': 1, 'session': self.session, 'sequence': snapshot.sequence, 'ageMs': age,
            'validForMs': snapshot.lifetime - age, 'lanes': snapshot.payload}


class RoadPreviewState:
  """RoadPreviewRelay (v140-road-preview): the latest road preview / road limit, passed through with ageMs added."""
  MAX_CHARS = 12000
  MAX_AGE_MS = 4000

  def __init__(self):
    self.session = ''
    self.sequence = -1
    self.data = None
    self.received = 0

  def accept(self, payload, now: int, wall_now: int):
    try:
      if not isinstance(payload, str) or len(payload) > self.MAX_CHARS:
        return
      value = strict_json(payload)
      version, session, observed, sequence = (value.get(key) for key in ('version', 'session', 'observedAtMs', 'sequence'))
      if type(version) not in (int, float) or version != 1 or not isinstance(session, str) or len(session) != 36:
        return
      if type(observed) not in (int, float) or not -2000 <= wall_now - int(observed) <= 4000:
        return
      if type(sequence) not in (int, float):
        return
      if session == self.session and int(sequence) <= self.sequence:
        return
      self.session, self.sequence, self.data, self.received = session, int(sequence), payload, now
    except (Invalid, TypeError, ValueError, OverflowError):
      return

  def feedback(self, now: int, wall_now: int):
    if self.data is None or now - self.received > self.MAX_AGE_MS:
      return None
    value = json.loads(self.data)
    value['ageMs'] = max(0, wall_now - int(value['observedAtMs']))
    return value


CAMERA_APP = 'com.navdy.carrot.test'
CAMERA_SOURCE = 'CARROT_NAVDY_CAMERA_TEST'
GUIDANCE_SOURCE = 'WAYON_TMAP_GUIDANCE_V1'
ROAD_PREVIEW_SOURCE = 'WAYON_TMAP_ROAD_PREVIEW_V1'
MODEL_V1 = 'WAYON_MODEL_NAVIGATION_V1'
MODEL_V2 = 'WAYON_MODEL_NAVIGATION_V2'
MODEL_RECEIPT = 'WAYON_MODEL_NAVIGATION_RECEIPT_V2'
MODEL_CHALLENGE = 'WAYON_MODEL_NAVIGATION_CHALLENGE_V2'
DIGITS = re.compile(r'[0-9]+')


def _has(text, *needles):
  text = (text or '').lower()
  return any(needle in text for needle in needles)


class CameraState:
  """TrafficIncidentWidgetPresenter (v198): the last enforcement camera notification, cleared by "Camera Clear" /
  "No camera" and 6 s after the last camera notification."""
  EXPIRE_MS = 6000
  NONE = {'cameraSpeedKph': 0, 'cameraSource': 'trafficNotification', 'cameraType': 'fixed', 'cameraDistance': ''}

  def __init__(self):
    self.note = None
    self.received = 0

  @staticmethod
  def is_camera(note) -> bool:
    if note.source_id == GUIDANCE_SOURCE:
      return False
    return (note.app_id == CAMERA_APP or note.source_id == CAMERA_SOURCE
            or _has(note.title, 'camera', '카메라') or _has(note.subtitle, 'camera', '카메라')
            or _has(note.message, 'camera', '카메라', '단속', '과속'))

  def accept(self, note, now: int):
    if (note.title or '').lower() == 'camera clear' or (note.message or '').lower() == 'no camera':   # equalsIgnoreCase
      self.note = None
      return
    self.note, self.received = note, now

  def feedback(self, now: int) -> dict:
    note = self.note
    if note is not None and now - self.received >= self.EXPIRE_MS:
      note = self.note = None
    if note is None:
      return dict(self.NONE)
    speed = 0
    for text in (note.title, note.subtitle, note.message):
      match = DIGITS.search(text or '')
      if match:
        speed = int(match[0]) if len(match[0]) <= 9 else 0   # parseInt overflow is 0 on the HUD
        break
    texts = (note.title, note.subtitle, note.message)
    kind = ('mobile' if any(_has(text, 'mobile', '이동식') for text in texts)
            else 'section' if any(_has(text, 'section', '구간') for text in texts) else 'fixed')
    # The subtitle, or the message only when the frame has no subtitle at all (an empty one stays empty). The HUD
    # shows "320 m" when neither is there; a made-up distance would never count down, so the comma gets none and drops
    # that camera instead.
    distance = note.subtitle if note.subtitle is not None else note.message if note.message is not None else ''
    digits = re.sub(r'[^0-9]', '', distance)   # every digit, so "1,250 m" is 1250
    if 'km' not in distance.lower() and digits and len(digits) <= 9 and int(digits) >= 1000:
      tenths = (int(digits) + 50) // 100
      distance = f'{tenths // 10}.{tenths % 10}km'
    return {'cameraSpeedKph': abs(speed), 'cameraSource': 'trafficNotification', 'cameraType': kind,
            'cameraDistance': distance}


class MusicState:
  """The HUD's MusicManager as NavigationFeedbackRelay.music() read it: whether the current track plays. The manager
  starts with an empty PLAYBACK_NONE track, so that is "not playing" before any track too. PLAYBACK_NONE updates are
  ignored, and so is a different track's pause while a track plays. Not ported: the HUD's special case for a PAUSED
  update whose position equals the track's duration (end of track)."""
  NONE, PLAYING = 1, 5

  def __init__(self):
    self.track = None
    self.playing = False

  def accept(self, payload: bytes):
    values = {}
    for field, _wire, value in fields(payload):
      values[field] = value
    state = values.get(1)
    if not isinstance(state, int) or state == self.NONE:
      return
    track = tuple(values.get(key) if isinstance(values.get(key), bytes) else b'' for key in (3, 4, 5))
    playing = state == self.PLAYING
    if self.track is not None and self.playing and not playing and track != self.track:
      return
    self.track, self.playing = track, playing

  def feedback(self):
    return {'playing': self.playing}


# --- model navigation (v162-model-navigation) ---
MODEL_TTL = 2000
MODEL_CHUNK = 1024
MODEL_MAX_POINTS = 8192
MODEL_MAX_ROUTE = 65536
MODEL_MAX_INPUT = 147456
MANEUVER_TYPES = {'turn', 'continue', 'new name', 'merge', 'on ramp', 'off ramp', 'fork', 'end of road', 'roundabout',
                  'rotary', 'roundabout turn', 'exit roundabout', 'exit rotary', 'depart', 'arrive', 'notification'}
MANEUVER_MODIFIERS = {'', 'uturn', 'sharp right', 'right', 'slight right', 'straight', 'slight left', 'left',
                      'sharp left'}
NONCE = re.compile(r'[0-9a-f]{32}')
SHA256 = re.compile(r'[0-9a-f]{64}')


def strict_object(text, bound: int) -> dict:
  """ModelNavigationState.strictObject: bounded, one object, no duplicate keys, no non-finite numbers, 16 levels."""
  if not isinstance(text, str) or len(text) > bound or len(text.encode('utf-8')) > bound:
    raise Invalid('model navigation input exceeds bound')
  return strict_json(text, max_depth=16)


def ident(root: dict, key: str) -> str:
  value = root[key]
  if not isinstance(value, str) or not 1 <= len(value) <= 64 or any(not 32 <= ord(c) <= 126 for c in value):
    raise Invalid(f'{key}: identifier required')
  return value


def optional_ident(root: dict, key: str) -> str:
  return '' if key not in root or root[key] == '' else ident(root, key)


def number(root: dict, key: str, low: float, high: float):
  value = root[key]
  if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
    raise Invalid(f'{key}: number required')
  return int(value) if isinstance(value, float) and value.is_integer() else value   # org.json prints 12.0 as 12


def _polyline_value(encoded: str, offset: int):
  value = shift = 0
  while offset < len(encoded) and shift <= 30:
    b = ord(encoded[offset]) - 63
    offset += 1
    if not 0 <= b <= 63:
      raise Invalid('polyline character')
    value |= (b & 31) << shift
    if b < 32:
      if value > 0xffffffff or (shift > 0 and b == 0):
        raise Invalid('polyline value')
      return (~(value >> 1) if value & 1 else value >> 1), offset
    shift += 5
  raise Invalid('truncated polyline')


class _Route:
  __slots__ = ('id', 'encoded', 'points', 'sha')

  def __init__(self, route_id, encoded, points, sha):
    self.id, self.encoded, self.points, self.sha = route_id, encoded, points, sha

  def count(self):
    return (len(self.encoded) + MODEL_CHUNK - 1) // MODEL_CHUNK


def parse_route(value, route_id: str) -> _Route:
  if not isinstance(value, dict):
    raise Invalid('route must be an object')
  encoded = value['polyline6']
  if not isinstance(encoded, str):
    raise Invalid('polyline6 must be a string')
  points = integer(value, 'pointCount', 2, MODEL_MAX_POINTS)
  sha = value['sha256']
  if not isinstance(sha, str) or not SHA256.fullmatch(sha) or not 4 <= len(encoded) <= MODEL_MAX_ROUTE:
    raise Invalid('route identity')
  lat = lon = count = offset = 0
  while offset < len(encoded):
    delta, offset = _polyline_value(encoded, offset)
    lat += delta
    delta, offset = _polyline_value(encoded, offset)
    lon += delta
    count += 1
    if abs(lat) > 85051128 or abs(lon) > 180000000 or count > MODEL_MAX_POINTS:
      raise Invalid('route point')
  if count != points or sha != hashlib.sha256(encoded.encode('utf-8')).hexdigest():
    raise Invalid('route digest')
  return _Route(route_id, encoded, points, sha)


def parse_maneuver(value) -> dict:
  if not isinstance(value, dict):
    raise Invalid('maneuver must be an object')
  kind = ident(value, 'type')
  modifier = value['modifier']
  if not isinstance(modifier, str) or kind not in MANEUVER_TYPES or modifier not in MANEUVER_MODIFIERS:
    raise Invalid('maneuver')
  return {'type': kind, 'modifier': modifier, 'distanceMeters': number(value, 'distanceMeters', 0, 10_000_000)}


class _Entry:
  __slots__ = ('nonce', 'issued', 'receipted', 'consumed', 'valid')

  def __init__(self, nonce, issued):
    self.nonce, self.issued = nonce, issued
    self.receipted = self.consumed = False
    self.valid = True


class ModelChallenges:
  """ModelNavigationChallenges: at most 8 outstanding nonces, at least 200 ms apart. The phone sends a model
  observation only against a nonce it got less than 2 s earlier, and the receipt frees the slot's send credit."""
  SLOTS = 8
  GAP_MS = 200

  def __init__(self, token=secrets.token_hex):
    self.token = token
    self.entries = [None] * self.SLOTS
    self.last_issue = -1
    self.last_now = -1
    self.failed = False

  def _clock(self, now):
    if now < 0 or now < self.last_now:
      self.failed = True
      self.clear()
    self.last_now = now
    return not self.failed

  def issue(self, now: int):
    if not self._clock(now) or (self.last_issue >= 0 and now - self.last_issue < self.GAP_MS):
      return None
    slot = -1
    for i, entry in enumerate(self.entries):
      if entry is None:
        slot = i
        break
      # A receipt releases transport credit, not the proof's original deadline.
      reusable = entry.receipted and (entry.consumed or not entry.valid or now - entry.issued >= MODEL_TTL)
      if reusable and (slot < 0 or entry.issued < self.entries[slot].issued):
        slot = i
    if slot < 0:   # expiry does not free send credit: the outbound queue may be stalled
      return None
    nonce = self.token(16)
    self.entries[slot] = _Entry(nonce, now)
    self.last_issue = now
    return nonce

  def _find(self, nonce):
    if not isinstance(nonce, str) or not NONCE.fullmatch(nonce):
      return None
    return next((entry for entry in self.entries if entry is not None and entry.nonce == nonce), None)

  def receipt(self, payload, now: int):
    if not self._clock(now):
      return
    try:
      root = strict_object(payload, 256)
      if integer(root, 'version', 2, 2) != 2 or root.get('kind') != 'receipt':
        return
      entry = self._find(root.get('nonce'))
      if entry is not None:
        entry.receipted = True
    except (Invalid, KeyError):
      return

  def consume(self, nonce, now: int) -> int:
    if not self._clock(now):
      return -1
    entry = self._find(nonce)
    if entry is None or entry.consumed or not entry.valid:
      return -1
    entry.receipted = entry.consumed = True
    age = now - entry.issued
    return age if 0 <= age < MODEL_TTL else -1

  def clear(self):
    self.entries = [None] * self.SLOTS   # cadence and clock failure stay across connections

  def invalidate(self):
    for entry in self.entries:
      if entry is not None:
        entry.valid = False


def challenge_payload(nonce: str, route_cache) -> str:
  """ModelNavigationSender.challengePayload: the phone's control parser takes only plain unescaped ASCII up to 512."""
  if not isinstance(nonce, str) or not NONCE.fullmatch(nonce):
    raise ValueError('nonce')
  value = {'version': 2, 'kind': 'challenge', 'nonce': nonce, 'routeCache': route_cache}
  text = json.dumps(value, separators=(',', ':'))
  if len(text) > 512 or any(not 32 <= ord(c) <= 126 or c in '\\\'/;' for c in text):
    value['routeCache'] = None
    text = json.dumps(value, separators=(',', ':'))
  return text


class _Producer:
  __slots__ = ('session', 'sequence', 'observed', 'received', 'age', 'blocked', 'retired')

  def __init__(self):
    self.session = None
    self.sequence = self.observed = self.received = self.age = 0
    self.blocked = False
    self.retired = set()


class _ModelSnapshot:
  __slots__ = ('source', 'session', 'sequence', 'route_id', 'active', 'off_route', 'maneuver', 'received', 'age')

  def __init__(self, source, session, sequence, route_id, active, off_route, maneuver, received, age):
    self.source, self.session, self.sequence, self.route_id = source, session, sequence, route_id
    self.active, self.off_route, self.maneuver, self.received, self.age = active, off_route, maneuver, received, age


class ModelNavigationState:
  """ModelNavigationState, version 2 only (the relay never feeds version 1 to it): one bounded route and the latest
  challenged observation, each valid for 2 s from the challenge that admitted it. Version 2 carries no position."""

  def __init__(self):
    self.producers = {}
    self.snapshot = None
    self.route = None
    self.last_now = -1
    self.clock_failed = False

  def _clock(self, now):
    if now < 0 or now < self.last_now:
      self.clock_failed = True
    self.last_now = now
    if self.clock_failed:
      self.clear()
    return not self.clock_failed

  def clear(self):
    self.snapshot = None
    self.route = None

  disable_v1 = clear
  disconnected = clear

  def accept_v2(self, text, now: int, challenges: ModelChallenges):
    if not self._clock(now):
      return
    try:
      root = strict_object(text, MODEL_MAX_INPUT)
      integer(root, 'version', 2, 2)
      source = ident(root, 'source')
      if source not in ('tmap', 'naver'):
        raise Invalid('source')
      session = ident(root, 'session')
      sequence = integer(root, 'sequence', 1, SAFE_MAX)
      active, off_route = boolean(root, 'active'), boolean(root, 'offRoute')
      producer = self.producers.get(source)
      snapshot = self.snapshot
      if 'kind' in root:
        if root['kind'] != 'withdrawal' or active or not off_route:
          raise Invalid('withdrawal')
        optional_ident(root, 'routeId')
        if producer is not None and session == producer.session and sequence >= producer.sequence:
          producer.sequence = sequence
          # A route-independent withdrawal includes a pending reroute never seen here.
          if snapshot is not None and source == snapshot.source and session == snapshot.session:
            self.clear()
          challenges.invalidate()
        elif producer is None or session != producer.session:
          # A newly selected producer may withdraw before its first active write: old same-source readiness is unsafe.
          if snapshot is not None and source == snapshot.source:
            self.clear()
          challenges.invalidate()
        return
      if producer is None:
        producer = self.producers[source] = _Producer()
      if session in producer.retired or producer.blocked:
        return
      same_session = session == producer.session
      if same_session and sequence <= producer.sequence:
        # A cancellation can withdraw, but a replay can never refresh any deadline.
        if not active and snapshot is not None and snapshot.source == source and snapshot.session == session:
          self.clear()
        return
      if not same_session and producer.session is not None:
        if len(producer.retired) >= 16:
          producer.blocked = True
          self.clear()
          return
        producer.retired.add(producer.session)
      # Consume the native identity even if its route or clock is unusable: a later old observation cannot undo it.
      producer.session, producer.sequence = session, sequence
      if not same_session:
        producer.observed = 0
      observed = integer(root, 'observedAtMs', 1, SAFE_MAX)
      age = challenges.consume(root.get('nonce'), now)
      if age < 0 or root.get('position') is not None or age >= MODEL_TTL:
        raise Invalid('challenge, position or age')
      route_id = ident(root, 'routeId') if active and not off_route else optional_ident(root, 'routeId')
      maneuver = incoming = None
      if active and not off_route:
        maneuver = parse_maneuver(root['maneuver'])
        if root.get('route') is not None:
          incoming = parse_route(root['route'], route_id)
      same_identity = (snapshot is not None and source == snapshot.source and session == snapshot.session
                       and route_id == snapshot.route_id)
      if not same_identity or not active or off_route:
        self.route = None
      if incoming is not None:
        if self.route is not None and (self.route.sha != incoming.sha or self.route.points != incoming.points):
          raise Invalid('route changed under the same identity')
        self.route = incoming
      producer.observed, producer.received, producer.age = observed, now, age
      self.snapshot = _ModelSnapshot(source, session, sequence, route_id, active, off_route, maneuver, now, age)
    except (Invalid, KeyError, TypeError, ValueError):
      self.clear()

  def route_cache(self):
    snapshot, route = self.snapshot, self.route
    if (self.clock_failed or snapshot is None or route is None or not snapshot.active or snapshot.off_route
        or snapshot.route_id != route.id):
      return None
    # Geometry ownership only. Reading this cache never renews a guidance deadline.
    return {'source': snapshot.source, 'session': snapshot.session, 'routeId': route.id, 'sha256': route.sha,
            'pointCount': route.points, 'encodedLength': len(route.encoded)}

  @staticmethod
  def requested_index(request, route_id: str, count: int) -> int:
    query = request.get('modelRoute') if isinstance(request, dict) else None
    if not isinstance(query, dict) or query.get('routeId') != route_id:
      return 0
    try:
      index = integer(query, 'index', -1, 63)
    except Invalid:
      return 0
    return index if index < count else 0

  def feedback(self, request, now: int, budget: int):
    """The modelNavigation value, or None for JSON null. Leaves the chunk out (or the whole value) to fit `budget`."""
    snapshot = self.snapshot
    if not self._clock(now) or snapshot is None:
      return None
    age = snapshot.age + now - snapshot.received
    if not 0 <= age < MODEL_TTL:
      return None
    out = {'version': 1, 'source': snapshot.source, 'session': snapshot.session, 'sequence': snapshot.sequence,
           'active': snapshot.active, 'offRoute': snapshot.off_route, 'routeId': snapshot.route_id, 'ageMs': age,
           'validForMs': MODEL_TTL - age, 'maneuver': snapshot.maneuver}
    if _size(out) > budget:
      return None
    route = self.route
    if not snapshot.active or snapshot.off_route or route is None:
      return out
    index = self.requested_index(request, route.id, route.count())
    if index < 0:
      return out
    chunk = {'encoding': 'polyline6', 'index': index, 'count': route.count(), 'pointCount': route.points,
             'encodedLength': len(route.encoded), 'sha256': route.sha,
             'data': route.encoded[index * MODEL_CHUNK:(index + 1) * MODEL_CHUNK]}
    full = {**out, 'routeChunk': chunk}
    return full if _size(full) <= budget else out


def _dumps(value) -> str:
  return json.dumps(value, ensure_ascii=False, separators=(',', ':'), allow_nan=False)


def _size(value) -> int:
  return len(_dumps(value).encode('utf-8'))


def _fits(ack) -> bool:
  """Within what the comma's reader takes from the HUD: one 32 KiB line, 32 levels (transport.parse_response)."""
  return _size(ack) + 1 <= MAX_ACK and depth(ack) <= 32


MAX_ACK = 32768
MODEL_PREFIX = ',"modelNavigation":'
LANE_PREFIX = ',"laneFeedback":'


class PhoneHud:
  """Everything the HUD kept from the phone, and the ACK it built from it for each comma display frame.

  PhoneLink calls receive/outgoing/link_changed from its own thread, PhoneTransport calls ack from the bridge loop;
  one lock covers all of it. The clocks are read after taking the lock, so two callers can never make the monotonic
  clock look as if it ran backwards (that fails the model navigation for good, as on the HUD). time.monotonic()
  stands in for the HUD's elapsedRealtime and the comma's NTP wall clock for the HUD's wall clock.

  `media` (a PhoneMediaRelay, the bridge passes one) also gets every music frame, outside this lock, and its tick()
  runs on PhoneLink's loop; without it the music only sets the ACK's playing flag, as before."""
  def __init__(self, monotonic=time.monotonic, wall=time.time, token=secrets.token_hex,  # noqa: TID251 -- see above
               media=None):
    self.lock = threading.Lock()
    self.media = media
    self.monotonic = monotonic
    self.wall = wall
    self.guidance = GuidanceState()
    self.road = RoadPreviewState()
    self.camera = CameraState()
    self.music = MusicState()
    self.model = ModelNavigationState()
    self.challenges = ModelChallenges(token)
    self.connected = False

  def _clocks(self) -> tuple[int, int]:
    return int(self.monotonic() * 1000), int(self.wall() * 1000)

  def link_changed(self, connected: bool):
    if self.media is not None:
      self.media.link_changed(connected)
    with self.lock:
      self.connected = connected
      # A new phone connection is a new epoch for the challenges and the model route, like the HUD's pump().
      self.challenges.clear()
      self.model.disconnected()
      # A camera carries no age in the ACK: one from before a drop must not come back with its old distance. The
      # guidance and the road preview keep theirs; they carry their age, and the phone's resend of an unchanged
      # guidance on connect stays a duplicate, as on the HUD (it may be older than the phone says).
      self.camera = CameraState()
      if not connected:
        self.music = MusicState()

  def tick(self):
    """PhoneLink's loop, about 10 times a second while the link is up: the media relay's writes."""
    if self.media is not None:
      self.media.tick()

  def receive(self, event):
    if event.type == TYPE_MUSIC and self.media is not None:
      payload = event.extensions.get(144)
      if payload is not None:
        self.media.accept(payload)
    with self.lock:
      now_ms, wall_ms = self._clocks()
      if event.type == TYPE_MUSIC:
        payload = event.extensions.get(144)
        if payload is not None:
          try:
            self.music.accept(payload)
          except ProtocolError:
            pass
        return
      if event.type != TYPE_NOTIFICATION:
        return
      try:
        note = event.notification()
      except ProtocolError:
        return   # a damaged notification body is skipped like any malformed frame; the stream itself is intact
      if note is None:
        return
      source = note.source_id
      if source in (MODEL_V1, MODEL_V2, MODEL_RECEIPT, MODEL_CHALLENGE):
        if source == MODEL_V1:
          self.model.disable_v1()
        elif source == MODEL_RECEIPT:
          self.challenges.receipt(note.message, now_ms)
        elif source == MODEL_V2:
          self.model.accept_v2(note.message, now_ms, self.challenges)
      elif source == ROAD_PREVIEW_SOURCE:
        self.road.accept(note.message, now_ms, wall_ms)
      elif source == GUIDANCE_SOURCE:
        self.guidance.accept(note.message, now_ms, wall_ms)
      elif CameraState.is_camera(note):
        self.camera.accept(note, now_ms)

  def outgoing(self) -> list[bytes]:
    """Frames for the phone: a model navigation challenge whenever a slot and the 200 ms cadence allow."""
    with self.lock:
      if not self.connected:
        return []
      nonce = self.challenges.issue(self._clocks()[0])
      if nonce is None:
        return []
      payload = challenge_payload(nonce, self.model.route_cache())
    return [encode_notification(47104, '', payload, '', MODEL_CHALLENGE)]

  def camera_limit(self) -> int:
    """TrafficIncidentWidgetPresenter.getLastCameraSpeedLimit: the camera's limit, negative for a mobile camera (the
    ambient overspeed warning ignores it then), 0 without a camera."""
    with self.lock:
      camera = self.camera.feedback(self._clocks()[0])
    return -camera['cameraSpeedKph'] if camera['cameraType'] == 'mobile' else camera['cameraSpeedKph']

  def ack(self, request) -> dict:
    """The HUD's ACK for one comma display frame, as a fresh dict (consumers may change it)."""
    with self.lock:
      if not self.connected:
        raise ConnectionError('phone_link_down')   # dropped after PhoneTransport looked: nothing new to report
      now_ms, wall_ms = self._clocks()
      ack = self.camera.feedback(now_ms)
      ack['roadPreview'] = self.road.feedback(now_ms, wall_ms)
      guidance = ack['navigationFeedback'] = self.guidance.feedback(now_ms)
      ack['music'] = self.music.feedback()
      if not _fits(ack):
        ack['navigationFeedback'] = None   # appendFeedback: the guidance gives way
        if not _fits(ack):
          # The HUD failed the whole ACK here. The preview gives way instead, then the camera text (nothing else left
          # can be this large), and the guidance comes back if it fits after that.
          ack['roadPreview'] = None
          if not _fits(ack):
            ack.update(CameraState.NONE)
          if _fits({**ack, 'navigationFeedback': guidance}):
            ack['navigationFeedback'] = guidance
      used = _size(ack) - 1   # the open object, without its closing brace
      budget = MAX_ACK - used - len(MODEL_PREFIX) - 2
      # Never truncate old fields to fit optional data.
      if budget >= 4:
        model = self.model.feedback(request, now_ms, budget)
        if len(_dumps(model).encode('utf-8')) <= budget:
          ack['modelNavigation'] = model
          used += len(MODEL_PREFIX) + len(_dumps(model).encode('utf-8'))
      lanes = self.guidance.lane_feedback(now_ms)
      room = MAX_ACK - used - len(LANE_PREFIX) - 2
      if lanes is not None and _size(lanes) <= room:
        ack['laneFeedback'] = lanes
      elif room >= 4:
        ack['laneFeedback'] = None
      return json.loads(_dumps(ack))
