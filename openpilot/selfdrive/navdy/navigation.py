"""Bounded Navdy feedback, separate from vehicle control and USB ownership."""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
import threading
import time

from openpilot.selfdrive.carrot.carrot_navi_control import (
  CarrotNaviControl, NaviGuidanceControl, NaviRouteControl, NaviSpeedControl,
  NaviTrafficControl, NaviVehicleControl,
)
from openpilot.selfdrive.carrot.lane_index import navi_lane_state
from openpilot.selfdrive.carrot.pass_conditions import ROAD_MAX_NS
from openpilot.selfdrive.navdy.model_navigation import ModelNavigationTracker
from openpilot.selfdrive.navdy.feedback import is_no_observation
from openpilot.selfdrive.navdy.section import SectionTracker

FEEDBACK_PATH = Path('/dev/shm/navdy-feedback.json')
STATUS_PATH = Path('/dev/shm/navdy-status.json')
MAX_FRAME_BYTES = 32768
LINK_TTL = 2.0
SOURCE_TTL = 4.0


def number(value, minimum, maximum):
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    return None
  return value if math.isfinite(value) and minimum <= value <= maximum else None


def camera_distance(value):
  if not isinstance(value, str):
    return None
  match = re.fullmatch(r'\s*(\d+(?:\.\d+)?)\s*(m|km)\s*', value.lower())
  if match is None:
    return None
  distance = float(match[1]) * (1000 if match[2] == 'km' else 1)
  return int(distance) if 0 < distance <= 10000 else None


def camera_section(packet, previous=None):
  """TMAP's own section camera (PhoneHud's cameraSection) as (phase, limit, distance), or None.

  While TMAP shows another camera inside a section, the section stays as it was last told (previous): Carrot counts its
  distance down, and TMAP clears the camera or tells the section again."""
  value, limit = packet.get('cameraSection'), packet.get('cameraSpeedKph')
  if not isinstance(value, dict) or packet.get('cameraSource') != 'trafficNotification':
    return None
  phase, distance = value.get('phase'), value.get('distanceM')
  if packet.get('cameraType') in ('fixed', 'mobile') and type(phase) is int and phase == 0:
    return previous if previous is not None and previous[0] in (2, 3) else None
  if packet.get('cameraType') != 'section' or type(limit) is not int or not 20 <= limit <= 140:
    return None
  if type(phase) is not int or not 1 <= phase <= 3 or type(distance) is not int or not 0 < distance <= 100000:
    return None
  return phase, limit, distance


# Route preview (TMAP RoadPreviewSender, Naver through the phone bridge): the phone matches its position to the route
# and samples the next 400 m every 5 m as east/north offsets in metres from that point, once per second.
PREVIEW_MAX_AGE = 2.5
# The preview's age is the comma's wall clock minus the phone's observedAtMs when it arrives (both network-synced; the
# comma was 0.13 s ahead of the phone on 2026-11-16), then the comma's monotonic clock: never the HUD's ageMs (the HUD
# clock was 1.3 s behind the phone that day and the HUD clamps negative ages to 0), and a later wall-clock step does
# not change it. A comma clock this far behind the phone cannot give an age; one never NTP-synced since boot is not
# trusted at all.
PREVIEW_CLOCK_SLACK = 0.5
CLOCK_SYNCED_PATH = Path('/run/systemd/timesync/synchronized')
PREVIEW_PRODUCERS = 16
PREVIEW_POINTS = (7, 81)
PREVIEW_STEP_M = (3.0, 7.0)
PREVIEW_MAX_OFFSET_M = 500.0


def lane_packet(value):
  """(session, sequence, lanes, ageMs, validForMs) of a valid Navdy v194 laneFeedback, else None. Only type checks and
  comparisons, never a float conversion, so no value can raise (a 400-digit ageMs is just invalid)."""
  if not isinstance(value, dict) or type(value.get('version')) is not int or value['version'] != 1:
    return None
  session, sequence = value.get('session'), value.get('sequence')
  age = value.get('ageMs')
  if type(age) not in (int, float) or not 0 <= age <= SOURCE_TTL * 1000:   # NaN fails the comparison too
    age = None
  valid_for = value.get('validForMs')
  lanes = value.get('lanes')
  if (not isinstance(session, str) or not 1 <= len(session) <= 64 or type(sequence) is not int
      or not 0 <= sequence <= 2**53 or age is None or type(valid_for) is not int
      or not 0 <= valid_for <= SOURCE_TTL * 1000 or not isinstance(lanes, dict)):
    return None
  return session, sequence, lanes, age, valid_for


@dataclass(frozen=True)
class RoutePreview:
  points: tuple   # ((east, north), ...) metres from the matched position at observation, 5 m apart
  age: float      # seconds since the phone observed it
  key: tuple      # (session, sequence): one observation
  min_age: float = 0.0   # seconds since the comma received it: a lower bound of age that needs no clock
  route: tuple = ()      # (session, routeId): a new route starts the road map again


def clock_synced(path=CLOCK_SYNCED_PATH):
  """systemd-timesyncd creates this file once the clock is NTP-synchronized."""
  return path.exists()


def preview_points(value):
  """The preview's points as a tuple of (east, north) floats, or None unless every point is a sane 5 m step on from
  the origin (same bounds as the v140 shadow evaluator)."""
  if not isinstance(value, list) or not PREVIEW_POINTS[0] <= len(value) <= PREVIEW_POINTS[1]:
    return None
  points = []
  for item in value:
    if not isinstance(item, list) or len(item) != 2:
      return None
    east, north = (number(v, -PREVIEW_MAX_OFFSET_M, PREVIEW_MAX_OFFSET_M) for v in item)
    if east is None or north is None:
      return None
    points.append((float(east), float(north)))
  if math.hypot(*points[0]) > 1.0:
    return None
  if not all(PREVIEW_STEP_M[0] <= math.dist(a, b) <= PREVIEW_STEP_M[1] for a, b in zip(points, points[1:])):
    return None
  return tuple(points)


def display_name(value):
  """A place or road name from the phone for display: one stripped line of at most 64 characters, '' otherwise."""
  if not isinstance(value, str):
    return ''
  text = ' '.join(value.split())
  return text[:64] if text.lower() != 'null' else ''


def route_traffic(guidance):
  """The route ahead as (length, ((end m, status), ...)): G free, O slow, R jammed, U not known. Naver has no traffic
  for small roads, so nearly every route has a U stretch (at least the last one to the destination)."""
  total = guidance.get('trafficTotalMeters')
  items = guidance.get('trafficSegments')
  if type(total) is not int or not 1 <= total <= 10000000 or not isinstance(items, list) or not 1 <= len(items) <= 64:
    return 0, ()
  segments = []
  previous = 0
  for item in items:
    if not isinstance(item, dict):
      return 0, ()
    end, status = item.get('endM'), item.get('status')
    if type(end) is not int or not previous < end <= total or status not in ('G', 'O', 'R', 'U'):
      return 0, ()
    segments.append((end, status))
    previous = end
  return total, tuple(segments)


class FeedbackTracker:
  def __init__(self):
    self.received_at = -math.inf
    self.components = {}
    self.sequences = {}
    self.revision = 0
    self.revisions = {'road': 0, 'guidance': 0, 'camera': 0}
    self.camera = None
    self.camera_section = None   # camera_section() of the latest packet
    # The camera section was last seen without a guided route: "guidance is not active" is then no news, not its end.
    self.section_unguided = False
    self.extended = False
    self.speed_signature = None
    self.speed_sequence = 0
    self.highway_ns = 0
    self.highway_observed_ms = 0
    self.highway_fix = None
    self.section = SectionTracker()
    # The route preview keeps its own producer state, apart from the 'road' component the road limit uses: a
    # producer's observation counts once, in sequence order, so a late packet of a producer that has since sent a
    # newer one (or of one replaced by another app) cannot bring back an old route; an app that comes back sends
    # higher sequences and is accepted again.
    self.preview_sequences = OrderedDict()
    self.preview = None   # (key, points, arrived (monotonic), age on arrival)
    self.preview_observed = 0.0   # observedAtMs of the observation deciding the preview
    self.clock_synced = clock_synced
    self.clock_checked = (-math.inf, False)
    # TMAP's lanes (Navdy v194 laneFeedback, split off the guidance by the HUD with their own sequence and age):
    # (session, sequence, lanes, captured, deadline). Log-only; never a revision, so no consumer of the guidance,
    # road or camera sees them.
    self.lanes = None

  def _component(self, name, value, received_at):
    if value is None:
      if self.components.pop(name, None) is not None:
        self.revision += 1
        self.revisions[name] += 1
      return
    if not isinstance(value, dict) or type(value.get('version')) is not int or value['version'] != 1:
      return
    session, sequence = value.get('session'), value.get('sequence')
    age = number(value.get('ageMs'), 0, SOURCE_TTL * 1000)
    if (not isinstance(session, str) or not 1 <= len(session) <= 64
        or type(sequence) is not int or not 0 <= sequence <= 2**53 or age is None):
      return
    valid_for = value.get('validForMs')
    if valid_for is not None and (type(valid_for) is not int or not 0 <= valid_for <= SOURCE_TTL * 1000):
      return
    deadline = received_at + valid_for / 1000 if valid_for is not None else received_at - age / 1000 + SOURCE_TTL
    previous = self.sequences.get(name)
    if previous is not None and previous[0] == session and sequence <= previous[1]:
      if sequence == previous[1] and name in self.components:
        old_value, captured, old_deadline = self.components[name]
        self.components[name] = old_value, captured, min(old_deadline, deadline)
      return
    self.sequences[name] = (session, sequence)
    self.components[name] = (value, received_at - age / 1000, deadline)
    self.revision += 1
    self.revisions[name] += 1

  def _clock_ok(self, now):
    if not 0 <= now - self.clock_checked[0] < 10.0:
      self.clock_checked = (now, bool(self.clock_synced()))
    return self.clock_checked[1]

  def _accept_preview(self, value, present, received_at, received_wall):
    if value is None:
      if present:
        self.preview = None   # the HUD has no fresh preview
      return
    if not isinstance(value, dict) or type(value.get('version')) is not int or value['version'] != 1:
      return
    session, sequence = value.get('session'), value.get('sequence')
    observed = number(value.get('observedAtMs'), 1, 2**53)
    if (not isinstance(session, str) or not 1 <= len(session) <= 64 or type(sequence) is not int or sequence < 0
        or observed is None):
      return
    last = self.preview_sequences.get(session)
    if last is not None and sequence <= last:
      return   # the same observation again, or an older one arriving late
    self.preview_sequences[session] = sequence
    self.preview_sequences.move_to_end(session)
    while len(self.preview_sequences) > PREVIEW_PRODUCERS:
      self.preview_sequences.popitem(last=False)
    clock_age = received_wall - observed / 1000
    # An observation older than the one deciding now (another producer's late packet), outside the usable age (too
    # old, or from the future by more than the clock slack), or timed by a clock that cannot be trusted changes
    # nothing, not even the reference time; the age is only fixed by a clock NTP-synced at that moment.
    if (observed < self.preview_observed or not -PREVIEW_CLOCK_SLACK <= clock_age <= PREVIEW_MAX_AGE
        or not self._clock_ok(received_at)):
      return
    self.preview_observed = observed
    self.preview = None   # the newest observation decides, even when it carries no usable window
    points = preview_points(value.get('points'))
    if value.get('guidance') is not True or value.get('reason') != 'ok' or points is None:
      return
    route_id = value.get('routeId')
    self.preview = ((session, sequence), points, received_at, max(0.0, clock_age),
                    (session, route_id if type(route_id) is int else None))

  def _accept_highway(self, road, previous, received_at, wall):
    # A current road type travels with the posted limit. laneFeedback
    # describes guidance points ahead and is deliberately not consulted.
    stored = self.components.get('road')
    if not stored or not isinstance(road, dict):
      self.highway_ns = 0
      return
    # The bridge can advance its sequence for the same GuidePoint. Keep
    # the original age only for an identical fix from the same producer.
    keys = ('version', 'session', 'observedAtMs', 'provider', 'roadLimitKph',
            'currentRoadCategory', 'currentRoadExpressway', 'guidance', 'reason')
    fix = tuple((type(road[k]), road[k]) if k in road else None for k in keys)
    observed = road.get('observedAtMs')
    if self.revisions['road'] == previous or observed == self.highway_observed_ms:
      if (fix != self.highway_fix or type(road.get('sequence')) is not int or
          road['sequence'] != stored[0]['sequence'] or not self._clock_ok(received_at)):
        self.highway_ns = 0
      return
    self.highway_ns = 0
    if type(observed) is not int or not self.highway_observed_ms < observed <= 2**53 or not self._clock_ok(received_at):
      return
    clock_age = wall - observed / 1000
    if not -PREVIEW_CLOCK_SLACK <= clock_age < ROAD_MAX_NS / 1e9:
      return
    self.highway_observed_ms = observed
    category = road.get('currentRoadCategory')
    if road.get('provider') == 'tmap':
      eligible = (type(category) is int and category in (0, 1) and road.get('guidance') is True
                  and road.get('reason') == 'ok' and 'currentRoadExpressway' not in road)
    else:
      # The phone bridge can attach a route preview. In that case
      # observedAtMs is the older of the route and road-limit observations.
      mode = road.get('reason')
      paired = ((mode == 'road_limit_only' and road.get('guidance', False) is False) or
                (mode == 'ok' and road.get('guidance') is True))
      eligible = (road.get('provider') == 'naver' and road.get('currentRoadExpressway') is True
                  and paired and 'currentRoadCategory' not in road)
    if eligible:
      self.highway_fix = fix
      self.highway_ns = max(0, round(min(stored[1], received_at - clock_age) * 1e9))

  def accept(self, packet, received_at, now, wall=None):
    if (not isinstance(packet, dict) or is_no_observation(packet) or number(received_at, 0, now) is None
        or now - received_at > LINK_TTL or received_at <= self.received_at):
      return False
    if received_at - self.received_at >= LINK_TTL:
      self.section.clear()
      self.camera_section = None
    self.received_at = received_at
    self.extended = 'navigationFeedback' in packet
    received_wall = (time.time() if wall is None else wall) - (now - received_at)
    previous_road = self.revisions['road']
    self._component('road', packet.get('roadPreview'), received_at)
    self._accept_highway(packet.get('roadPreview'), previous_road, received_at, received_wall)
    self._accept_preview(packet.get('roadPreview'), 'roadPreview' in packet, received_at, received_wall)
    old_session = self.sequences.get('guidance', ('',))[0]
    guidance_revision = self.revisions['guidance']
    self._component('guidance', packet.get('navigationFeedback'), received_at)
    if self.sequences.get('guidance', ('',))[0] != old_session:
      self.section.clear()
      self.section.supported = False
      self.camera_section = None
    raw_guidance, captured, deadline = self.components.get('guidance', (None, received_at, received_at))
    self.section.accept(raw_guidance.get('guidance') if raw_guidance else None,
                        received_at - captured, deadline, received_at)
    # Guidance stopped (as accepted, in sequence order, not a late packet): resuming needs a new window.
    if self.revisions['guidance'] != guidance_revision:
      stored = self.components.get('guidance')
      guidance = stored[0].get('guidance') if stored else None
      if stored is None or (isinstance(guidance, dict) and guidance.get('active') is False):
        self.preview = None
    try:
      self._accept_lanes(packet.get('laneFeedback'), received_at)
    except Exception:   # the log-only lanes must never break the guidance, camera or model updates around them
      self._accept_lanes(None, received_at)
    speed = packet.get('cameraSpeedKph')
    distance = camera_distance(packet.get('cameraDistance'))
    kind_value = packet.get('cameraType')
    kind = {'fixed': 1, 'mobile': 7, 'section': 4}.get(kind_value) if isinstance(kind_value, str) else None
    camera = None
    if (packet.get('cameraSource') == 'trafficNotification' and kind is not None
        and type(speed) is int and 20 <= speed <= 140 and distance is not None):
      camera = (kind, speed, distance)
    # An active guidance.section tells the section and its end itself: nothing to remember then.
    section = camera_section(packet, None if self.section.snapshot(received_at) else self.camera_section)
    if self.camera != camera or self.camera_section != section:
      self.camera, self.camera_section = camera, section
      self.revision += 1
      self.revisions['camera'] += 1
    return True

  def _fresh(self, name, now):
    value, captured_at, deadline = self.components.get(name, (None, -math.inf, -math.inf))
    if 0 <= now - captured_at < SOURCE_TTL and now < deadline:
      return value, now - captured_at
    if self.components.pop(name, None) is not None:
      self.revision += 1
      self.revisions[name] += 1
    return None, 0

  def route_preview(self, now):
    """The fresh route preview, or None. It needs the newest observation of a producer to be a guided ('ok') window
    while the HUD reports active guidance, observed no more than PREVIEW_MAX_AGE ago by an NTP-synced comma clock."""
    if not 0 <= now - self.received_at < LINK_TTL or self.preview is None or not self._clock_ok(now):
      return None
    raw_guidance, _ = self._fresh('guidance', now)
    guidance = raw_guidance.get('guidance') if raw_guidance else None
    if not isinstance(guidance, dict) or guidance.get('active') is not True:
      return None
    key, points, arrived, arrival_age, route = self.preview
    since = now - arrived
    if since < 0 or arrival_age + since > PREVIEW_MAX_AGE:
      return None
    return RoutePreview(points, arrival_age + since, key, since, route)

  def _accept_lanes(self, value, received_at):
    """Navdy v194 laneFeedback: {version, session, sequence, ageMs, validForMs, lanes}. null, absent or malformed (an
    older HUD, TMAP without lane export, a cleared HUD relay, an ACK without room) drops the lanes but keeps the last
    session, sequence and deadline, so a later repeat of that HUD snapshot cannot count as new or stretch its
    deadline. Same sequence rules as the guidance."""
    packet = lane_packet(value)
    last = self.lanes
    if packet is None:
      if last is not None:
        self.lanes = last[:2] + (None,) + last[3:]
      return
    session, sequence, lanes, age, valid_for = packet
    deadline = received_at + valid_for / 1000
    if last is not None and last[0] == session and sequence <= last[1]:
      if sequence == last[1]:
        self.lanes = (session, sequence, lanes, last[3], min(last[4], deadline))
      return
    self.lanes = (session, sequence, lanes, received_at - age / 1000, deadline)

  def lane(self, now):
    """Navi lane guidance (TMAP or Naver) from Navdy's laneFeedback (NaviLaneState), or None: link or lanes not fresh,
    guidance not active, or no lane export. For carrotMan.laneEstimate and AutoTurnControl 4 (carrot/atc_highway.py)."""
    if not 0 <= now - self.received_at < LINK_TTL or self.lanes is None:
      return None
    _, _, lanes, captured, deadline = self.lanes
    if lanes is None or not (0 <= now - captured < SOURCE_TTL and now < deadline) or lanes.get('active') is not True:
      return None
    return navi_lane_state(lanes, now - captured)

  def section_end(self, now):
    """Explicit, fresh producer evidence that a section cap must end: 'stopped', 'off_route' or ''.

    Expiry, suspension, a missing section or a lost link are not evidence of the
    physical section ending (GPS loss in a tunnel produces exactly these), so they
    return '' and Carrot may keep its distance-bounded hold.
    """
    if not 0 <= now - self.received_at < LINK_TTL:
      return ''
    raw_guidance, _ = self._fresh('guidance', now)
    guidance = raw_guidance.get('guidance') if raw_guidance else None
    if not isinstance(guidance, dict):
      return ''
    if guidance.get('active') is False:
      return '' if self.section_unguided else 'stopped'
    return 'off_route' if self.section.off_route else ''

  def snapshot(self, now):
    if not 0 <= now - self.received_at < LINK_TTL:
      self.section.clear()
      return None
    road, _ = self._fresh('road', now)
    raw_guidance, age = self._fresh('guidance', now)
    guidance = raw_guidance.get('guidance') if raw_guidance else None
    if not isinstance(guidance, dict) or guidance.get('active') is not True:
      guidance = {}
    road_limit = road.get('roadLimitKph') if road else None
    if type(road_limit) is not int or not 10 <= road_limit <= 200 or road_limit % 10:
      road_limit = None
    camera = self.camera
    section = self.section.snapshot(now)
    if not guidance:
      self.section.clear()
      section = None
    # An upgraded source owns section validity, including its explicit clear.
    if self.section.supported and camera is not None and camera[0] == 4:
      camera = None
    if guidance:
      self.section_unguided = False
    if section is None and self.camera_section is not None:
      # TMAP 11.8.4 leaves guidance.section inactive on a guided route, and sends no guidance without one; its section
      # camera still says where the section starts and how much of it is left.
      phase, limit, distance = self.camera_section
      if phase == 1:
        camera = (2, limit, distance) if distance <= 10000 else None
      else:
        section = ('tmap-camera', limit, distance)
        if camera is not None and camera[0] == 4:
          camera = None
        self.section_unguided = not guidance
    revision = self.revisions['guidance']
    sdi = guidance.get('sdi')
    # display only: the SDI slot's sign, whatever its kind (not part of the speed signature or any control input)
    sign = None
    if isinstance(sdi, dict) and type(sdi.get('type')) is int and 0 <= sdi['type'] <= 1000:
      sign_distance = number(sdi.get('distanceMeters'), 1, 10000)
      if sign_distance is not None:
        sign = (sdi['type'], int(sign_distance))
    bump_distance = None
    bump_selected = isinstance(sdi, dict) and type(sdi.get('type')) is int and sdi['type'] == 22
    if bump_selected:
      bump_distance = number(sdi.get('distanceMeters'), 1, 10000)
    # TMAP keeps a separate bump when another sign owns the single SDI slot.
    # Both independent components must still be fresh and guidance active.
    if not bump_selected and guidance and road and road.get('guidance') is True:
      bump_distance = number(road.get('bumpDistanceM'), 1, 2000)
    # A route/road heartbeat must not rewind Carrot's ego-motion distance estimate.
    signature = (road_limit, camera, bump_distance, section)
    if signature != self.speed_signature:
      self.speed_signature = signature
      self.speed_sequence += 1

    def turn(prefix):
      kind = guidance.get(prefix + 'Type')
      distance = number(guidance.get(prefix + 'DistanceMeters'), 0, 100000)
      present = type(kind) is int and 1 <= kind <= 2000 and distance is not None
      title = guidance.get('roadName', '') if prefix == 'primary' else ''
      return NaviGuidanceControl(present, revision, int(distance or 0), kind if present else -1,
                                 title[:256] if isinstance(title, str) else '',
                                 received_mono_time_ns=max(0, int((now - age) * 1e9)) if present else 0)

    signal = guidance.get('trafficSignal')
    traffic = NaviTrafficControl(False, revision)
    if isinstance(signal, dict) and signal.get('visible') is True and raw_guidance.get('validForMs') is not None:
      remaining = number(signal.get('remainingSeconds'), 0, 600)
      # The HUD exports its shortest signal/source deadline. Polling cannot
      # extend it; an older APK without that bound cannot supply a signal.
      signal_age = max(age, 2.5 - (self.components['guidance'][2] - now))
      remaining = max(0, int(remaining - signal_age)) if remaining is not None else 0
      lamps = [name for name in ('red', 'left', 'green') if signal.get(name) is True]
      lamp = lamps[0] if lamps else ''
      if lamp and remaining > 0:
        traffic = NaviTrafficControl(True, revision, True, int(number(guidance.get('primaryDistanceMeters'), 0, 100000) or 0),
                                     'navdy', lamp, remaining)
    speed = NaviSpeedControl(road_limit is not None or camera is not None or bump_distance is not None or section is not None,
                            self.speed_sequence, road_limit,
                            sdi_present=camera is not None, sdi_type=camera[0] if camera else -1,
                            sdi_speed_limit_kph=camera[1] if camera else 0, sdi_distance_m=camera[2] if camera else 0,
                            secondary_sdi_present=bump_distance is not None, secondary_sdi_type=22 if bump_distance is not None else -1,
                            secondary_sdi_distance_m=int(bump_distance or 0),
                            section_active=section is not None, section_session_id=section[0] if section else '',
                            section_speed_limit_kph=section[1] if section else 0,
                            section_remaining_distance_m=section[2] if section else 0,
                            sign_type=sign[0] if sign else -1, sign_distance_m=sign[1] if sign else 0)
    current, upcoming = turn('primary'), turn('secondary')
    traffic_total, traffic_segments = route_traffic(guidance)
    route = NaviRouteControl(bool(guidance), revision,
                             int(number(guidance.get('remainingDistanceMeters'), 0, 10000000) or 0),
                             int(number(guidance.get('remainingTimeSeconds'), 0, 604800) or 0),
                             traffic_total_m=traffic_total, traffic_segments=traffic_segments,
                             road_name=display_name(guidance.get('currentRoadName')),
                             destination_name=display_name(guidance.get('destinationName')))
    if not (speed.present or current.present or upcoming.present or route.present or traffic.present):
      return None
    # Preserve producer identity after component expiry, but reset Carrot's
    # distance history when either producer actually restarts.
    session = 'navdy:' + json.dumps([self.sequences.get(name, ('',))[0] for name in ('road', 'guidance')], separators=(',', ':'))
    highway_ns = 0
    if (guidance and road_limit and not self.section.off_route and self.highway_ns and
        0 <= round(now * 1e9) - self.highway_ns < ROAD_MAX_NS):
      highway_ns = self.highway_ns
    return CarrotNaviControl(session, NaviVehicleControl(False, revision), speed, current, upcoming, route, traffic,
                             guidance_active=bool(guidance), highway_mono_time_ns=highway_ns)


class NavigationReader:
  def __init__(self, path=FEEDBACK_PATH):
    self.path = Path(path)
    self.tracker = FeedbackTracker()
    self.model_tracker = ModelNavigationTracker()
    self.model_route_path = self.path.with_name(self.path.stem + '-model-route.json')
    self.model_route_stat = None
    self.model_route_token = None
    self.last_poll = -math.inf
    self.last_stat = None
    self.lock = threading.Lock()

  def read(self, now=None):
    with self.lock:
      return self._read(now)

  def _read(self, now):
    realtime = now is None
    now = time.monotonic() if realtime else now
    # A crossed deadline gets one last read even if another check already cleared it.
    model_expiring = self.last_poll < self.model_tracker.deadline <= now
    if now - self.last_poll >= 0.1 or model_expiring:
      self.last_poll = now
      try:
        info = self.path.stat()
        stamp = (info.st_mtime_ns, info.st_ino)
        if stamp != self.last_stat:
          self.last_stat = stamp
          with self.path.open('rb') as stream:
            data = stream.read(MAX_FRAME_BYTES + 1025)
          if len(data) <= MAX_FRAME_BYTES + 1024:
            value = json.loads(data)
            now = time.monotonic() if realtime else now
            packet = value.get('feedback')
            if not is_no_observation(packet):
              self.tracker.accept(packet, value.get('receivedAt'), now)
              token = value.get('modelRouteCacheToken')
              token = token if isinstance(token, str) and re.fullmatch(r'[0-9a-f]{32}', token) else None
              if token != self.model_route_token:
                self.model_tracker.clear_geometry()
                self.model_route_stat = None
              self.model_route_token = token
              self.model_tracker.accept(packet.get('modelNavigation') if isinstance(packet, dict) else None,
                                        value.get('receivedAt'), now)
              if self.model_tracker.current is None:
                self._invalidate_model(self.model_tracker.reason)
          else:
            self._invalidate_model('model_feedback_oversized')
      except (OSError, ValueError, TypeError, AttributeError):
        self._invalidate_model('model_feedback_missing')
    self.model_tracker._fresh(time.monotonic() if realtime else now)
    return self.tracker.snapshot(now)

  def section_end(self, now=None):
    with self.lock:
      return self.tracker.section_end(time.monotonic() if now is None else now)

  def lane(self, now=None):
    with self.lock:
      return self.tracker.lane(time.monotonic() if now is None else now)

  def route_preview(self, now=None):
    with self.lock:
      return self.tracker.route_preview(time.monotonic() if now is None else now)

  def _invalidate_model(self, reason):
    self.model_tracker.clear(reason)
    self.model_route_stat = None

  def model_read(self, now=None):
    realtime = now is None
    with self.lock:
      self._read(now)
      now = time.monotonic() if realtime else now
      if not self.model_tracker._fresh(now):
        return None
      if self.model_route_token is None:
        self.model_tracker.clear_geometry()
        self.model_tracker.reason = 'model_route_unverified'
        return None
      try:
        info = self.model_route_path.stat()
        stamp = info.st_ino, info.st_mtime_ns, self.model_tracker.current, self.model_route_token
        if stamp != self.model_route_stat or not self.model_tracker.points:
          with self.model_route_path.open('rb') as stream:
            data = stream.read(140001)
          cache = json.loads(data) if len(data) <= 140000 else None
          self.model_tracker.clear_geometry()
          if not isinstance(cache, dict) or cache.get('bridgeCacheToken') != self.model_route_token:
            self.model_tracker.reason = 'model_route_cache_mismatch'
            return None
          self.model_tracker.import_route(cache)
          self.model_route_stat = stamp
      except FileNotFoundError:
        # No sidecar is expected while the bridge is still assembling chunks.
        if self.model_tracker.points:
          self._invalidate_model('model_route_cache_missing')
      except (OSError, ValueError, TypeError, AttributeError):
        self._invalidate_model('model_route_cache_missing')
      return self.model_tracker.snapshot(time.monotonic() if realtime else now)

  def status(self):
    with self.lock:
      state = self._read(None)
      now = time.monotonic()
      connected = 0 <= now - self.tracker.received_at < LINK_TTL
      return {'connected': connected, 'extendedFeedback': self.tracker.extended,
              'modelRouteReady': bool(self.model_tracker.points),
              'modelNavigationReason': self.model_tracker.reason,
              'navigationFresh': state is not None,
              'reason': ('navdy_disconnected' if not connected else 'navdy_apk_feedback_update_required'
                         if not self.tracker.extended else 'navdy_navigation_stale' if state is None else '')}
