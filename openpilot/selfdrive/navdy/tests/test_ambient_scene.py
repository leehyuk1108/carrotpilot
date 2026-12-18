"""AmbientScene against the HUD's AmbientLightController rules (v7 source plus the v151-v195 patches)."""
from datetime import UTC, datetime

from openpilot.selfdrive.navdy import ambient_scene as scene_module
from openpilot.selfdrive.navdy.ambient_dark import off_override
from openpilot.selfdrive.navdy.ambient_scene import (OFF, ORANGE, START, AmbientScene, brightness_packet, color_packet,
                                                     is_brightness, is_color)
from openpilot.selfdrive.navdy.ambient_toggle import quiet_override

WALL = 1_790_000_000_000   # ms
DRIVE = {'displayPower': 'onroad', 'onroad': True, 'gear': 'drive', 'doorOpen': False}
PARKED = {'displayPower': 'offroad', 'onroad': False, 'gear': 'park', 'doorOpen': False}
RED = (255, 0, 0)


def iso(ms):
  return datetime.fromtimestamp(ms / 1000, UTC).strftime('%Y-%m-%dT%H:%M:%SZ')


class Rig:
  """A connected module that takes every packet at once; the bridge feeds a payload every 200 ms."""
  def __init__(self, profile=None):
    self.scene = AmbientScene(profile)
    self.now = 0
    self.sent = []
    self.scene.set_connected(True, self.now, self.wall())
    self.pump()

  def wall(self):
    return WALL + self.now

  def pump(self):
    while (packet := self.scene.take()) is not None:
      self.sent.append(packet)

  def feed(self, payload, *, brightness=50, speed=0, limit=0):
    self.scene.feed(payload, self.now, self.wall(), brightness=brightness, speed_kph=speed, camera_limit=limit)
    self.pump()
    self.tick()

  def tick(self):
    self.scene.tick(self.now, self.wall())
    self.pump()

  def run(self, ms, payload=None, **inputs):
    end, next_feed = self.now + ms, self.now + 200
    while self.now < end:
      self.now = min(end, self.now + 33)
      if payload is not None and self.now >= next_feed:
        next_feed += 200
        self.feed(payload, **inputs)
      else:
        self.tick()

  def mark(self):
    self.sent.clear()

  def levels(self):
    """(zone 1, zone 2) of every brightness packet since the mark; (0, 0) for an OFF."""
    return [(p[5], p[6]) if p[4] else (0, 0) for p in self.sent if is_brightness(p)]

  def last(self):
    bright = [p for p in self.sent if is_brightness(p)]
    colors = [p for p in self.sent if is_color(p)]
    return (bright[-1] if bright else None), (colors[-1] if colors else None)


def lit(rig, zone1, zone2, colors=(tuple(ORANGE), tuple(ORANGE))):
  assert rig.last() == (brightness_packet(True, zone1, zone2), color_packet(*colors)), rig.levels()[-3:]


def driving(profile=None, brightness=50):
  rig = Rig(profile)
  rig.feed(DRIVE, brightness=brightness)
  rig.run(1200, DRIVE, brightness=brightness)
  return rig


def test_packets_are_the_modules_own():
  assert START.hex() == '2e8101017c'
  assert OFF.hex() == '2e8d04000000006e'
  assert brightness_packet(True, 6, 60).hex() == '2e8d040048063ce4'
  assert color_packet(ORANGE, ORANGE).hex() == '2e8d080108ff6d2bff6d2b33'
  assert brightness_packet(False, 30, 30) == OFF


def test_connect_then_drive_fades_in_the_profile():
  rig = Rig()
  assert rig.sent == [START, OFF], 'the module keeps its last state: say what it should be first'
  rig.mark()
  rig.feed(DRIVE)
  rig.run(1200, DRIVE)
  levels = rig.levels()
  assert 10 <= len(levels) <= 20 and levels == sorted(levels), 'a one second fade in frames'
  lit(rig, 50, 60)
  night = driving(brightness=2)
  lit(night, 2, 60)   # zone 1 follows the light: the HUD gave 1-2 % at night


def test_ignition_off_gives_exit_courtesy_then_dark():
  rig = driving()
  rig.mark()
  rig.feed(PARKED)
  rig.run(1500, PARKED)
  lit(rig, 50, 100)
  rig.run(117_000, PARKED)
  assert rig.sent[-1] != OFF
  rig.run(3000, PARKED)
  assert rig.sent[-1] == OFF and not rig.scene.active


def test_doors_while_parked():
  rig = driving()
  rig.feed(PARKED)
  rig.run(125_000, PARKED)
  assert rig.sent[-1] == OFF
  opened = {**PARKED, 'doorOpen': True}
  rig.mark()
  rig.feed(opened)
  rig.run(1200, opened)
  lit(rig, 100, 100)
  rig.feed(PARKED)
  rig.run(19_000, PARKED)
  assert rig.sent[-1] != OFF, 'the lights stay 20 s after the door closes'
  rig.run(2500, PARKED)
  assert rig.sent[-1] == OFF


def test_onroad_door_uses_its_own_colors():
  rig = driving()
  opened = {**DRIVE, 'doorOpen': True}
  rig.feed(opened)
  rig.run(1200, opened)
  lit(rig, 20, 100, (RED, tuple(ORANGE)))
  rig.feed(DRIVE)
  rig.run(1200, DRIVE)
  lit(rig, 50, 60)


def test_reverse_is_dark_at_once():
  rig = driving()
  rig.mark()
  rig.feed({**DRIVE, 'gear': 'reverse'})
  assert rig.sent == [OFF], 'no fade: hard off in the same payload'
  rig.run(2000, {**DRIVE, 'gear': 'reverse'})
  assert rig.sent == [OFF]
  rig.feed(DRIVE)
  rig.run(1200, DRIVE)
  lit(rig, 50, 60)


def test_no_vehicle_data_is_dark_after_three_seconds():
  rig = driving()
  rig.mark()
  rig.run(2900, {'displayPower': 'unknown'})
  assert not rig.sent, 'an unknown power state is no data, not an instruction'
  rig.run(1300)
  assert rig.sent == [OFF] and rig.scene.timed_out, 'v198 blocks output once timed out: OFF at once, no fade'
  rig.feed(DRIVE)
  rig.run(1200, DRIVE)
  lit(rig, 50, 60)


def test_overspeed_blinks_by_day_and_stays_lit_at_night():
  rig = driving()
  rig.mark()
  rig.run(900, DRIVE, speed=62, limit=60)
  assert not rig.sent, 'over by 2 km/h for 1 s before the warning'
  rig.run(1600, DRIVE, speed=62, limit=60)
  assert rig.last()[1] == color_packet(RED, ORANGE)
  rig.mark()
  rig.run(2200, DRIVE, speed=62, limit=60)
  assert {z1 for z1, _ in rig.levels()} == {50, 23} and {z2 for _, z2 in rig.levels()} == {60}, rig.levels()
  rig.mark()
  rig.run(1900, DRIVE, speed=60, limit=60)
  assert set(rig.levels()) <= {(50, 60), (23, 60)}, 'the warning stays at least 2 s after it ends'
  rig.run(1500, DRIVE, speed=60, limit=60)
  lit(rig, 50, 60)

  night = driving(brightness=2)
  night.run(2500, DRIVE, brightness=2, speed=70, limit=60)
  night.mark()
  night.run(3000, DRIVE, brightness=2, speed=70, limit=60)
  assert not night.sent, 'below 8 % the warning is steady: nothing to resend'
  assert night.scene.overspeed and night.last() == (None, None)

  mobile = driving()
  mobile.mark()
  mobile.run(3000, DRIVE, speed=90, limit=-60)
  assert not mobile.sent, 'a mobile camera (negative limit) never warns'


def manual(ident, wall, *, block=False, zone1=([0, 0, 255], 30), zone2=([0, 255, 0], 40)):
  command = {'mode': 'manual', 'id': ident, 'expiresAt': iso(wall + 600_000),
             'zone1': {'rgb': zone1[0], 'brightness': zone1[1]}, 'zone2': {'rgb': zone2[0], 'brightness': zone2[1]}}
  if block:
    command['blockOverspeed'] = True
  return command


def test_a_manual_color_is_instant_and_the_dark_off_fades():
  rig = driving()
  rig.mark()
  payload = {**DRIVE, 'ambientOverride': manual('wayon-1', rig.wall())}
  rig.feed(payload)
  assert rig.levels() == [(30, 40)] and rig.last()[1] == color_packet((0, 0, 255), (0, 255, 0)), 'one frame, no fade'
  rig.run(1000, payload)
  assert rig.levels() == [(30, 40)], 'the same id again changes nothing'
  rig.mark()
  dark = {**DRIVE, 'ambientOverride': off_override(rig.wall() / 1000)}
  rig.feed(dark)
  rig.run(1200, dark)
  assert len(rig.levels()) > 5 and rig.sent[-1] == OFF, 'the comma dark-off keeps its fade'
  rig.mark()
  rig.feed({**DRIVE, 'ambientOverride': {'mode': 'auto'}})
  rig.run(1200, DRIVE)
  assert len(rig.levels()) > 5, 'releasing the dark-off fades back in'
  lit(rig, 50, 60)


def test_the_quiet_switch_blocks_the_overspeed_warning():
  rig = driving()
  quiet = {**DRIVE, 'ambientOverride': quiet_override(rig.wall() / 1000)}
  rig.feed(quiet)
  rig.run(1000, quiet)
  assert rig.sent[-1] == OFF
  rig.mark()
  rig.run(5000, quiet, speed=90, limit=60)
  assert not rig.sent and not rig.scene.overspeed


def seen_colors(rig):
  """Zone 1 colors the module shows since the mark: the color at every brightness packet that lights zone 1."""
  color, shown = None, []
  for packet in rig.sent:
    if is_color(packet):
      color = tuple(packet[5:8])
    elif is_brightness(packet) and packet[4] and packet[5] > 0 and color not in shown[-1:]:
      shown.append(color)
  return shown


def test_the_overspeed_red_lights_up_and_goes_out_red_from_the_dark_off():
  # 2026-12-18 night: the dark-off (white, both zones off) mixed into the warning's red over the fade, so the light came
  # on and went out through a pinkish white that looked white and glaring at 1 %.
  rig = driving(brightness=1)
  dark = {**DRIVE, 'ambientOverride': off_override(rig.wall() / 1000)}
  rig.feed(dark, brightness=1)
  rig.run(1500, dark, brightness=1)
  assert rig.sent[-1] == OFF
  rig.mark()
  rig.run(6000, dark, brightness=1, speed=110, limit=100)
  assert rig.scene.overspeed and seen_colors(rig) == [RED], seen_colors(rig)
  rig.run(5000, dark, brightness=1, speed=95, limit=100)
  assert not rig.scene.overspeed and rig.sent[-1] == OFF
  assert seen_colors(rig) == [RED], 'and it goes out red'
  rig.mark()
  rig.run(10000, dark, brightness=1, speed=95, limit=100)
  assert not rig.sent, 'dark again: nothing more goes out'
  rig.mark()
  rig.feed({**DRIVE, 'ambientOverride': {'mode': 'auto'}}, brightness=30)
  rig.run(1200, DRIVE, brightness=30)
  assert seen_colors(rig) == [tuple(ORANGE)], 'the release fades in orange, not from white'


def test_exit_courtesy_comes_back_when_the_quiet_switch_releases_at_ignition_off():
  rig = driving()
  quiet = quiet_override(rig.wall() / 1000)
  rig.feed({**DRIVE, 'ambientOverride': quiet})
  rig.run(1000, {**DRIVE, 'ambientOverride': quiet})
  rig.feed({**PARKED, 'ambientOverride': quiet})
  rig.run(4000, {**PARKED, 'ambientOverride': quiet})
  assert rig.sent[-1] == OFF
  rig.mark()
  rig.feed({**PARKED, 'ambientOverride': {'mode': 'auto'}})   # the switch lets go 5 s after ignition-off
  rig.run(1500, PARKED)
  assert rig.levels()[-1][1] == 100, 'the rest of the exit courtesy'
  rig.run(113_000, PARKED)
  assert rig.sent[-1] != OFF
  rig.run(3000, PARKED)
  assert rig.sent[-1] == OFF, 'only for what was left of the 120 s'

  late = driving()
  late.feed({**DRIVE, 'ambientOverride': quiet})
  late.feed({**PARKED, 'ambientOverride': quiet})
  late.run(11_000, {**PARKED, 'ambientOverride': quiet})
  late.mark()
  late.feed({**PARKED, 'ambientOverride': {'mode': 'auto'}})
  late.run(2000, PARKED)
  assert all(level == (0, 0) for level in late.levels()), 'released after 10 s: stays dark'


def test_a_wayon_profile_replaces_the_default():
  rig = driving()
  profile = {**scene_module.DEFAULT_PROFILE,
             'driving': {'zone1': {'rgb': [0, 0, 255], 'brightness': 10, 'automaticBrightness': False},
                         'zone2': {'rgb': [0, 255, 0], 'brightness': 30}}}
  rig.feed({**DRIVE, 'ambientOverride': {'mode': 'profile', 'profile': profile}})
  rig.run(1200, DRIVE)
  lit(rig, 10, 30, ((0, 0, 255), (0, 255, 0)))
  assert rig.scene.profile_changed and rig.scene.profile == profile


def test_reconnect_restores_and_shutdown_leaves_it_dark():
  rig = driving()
  rig.scene.set_connected(False, rig.now, rig.wall())
  assert rig.scene.take() is None
  rig.run(1000, DRIVE)
  rig.mark()
  rig.scene.set_connected(True, rig.now, rig.wall())
  rig.pump()
  assert rig.sent == [START]
  rig.run(1200, DRIVE)
  lit(rig, 50, 60)
  assert OFF not in rig.sent, 'the target again, faded in like the HUD (restoreActiveStateAfterConnect)'
  rig.mark()
  rig.scene.shutdown()
  rig.pump()
  assert rig.sent == [OFF]
  rig.run(5000)
  assert rig.sent == [OFF], 'no timer survives the shutdown'
  rig.feed(DRIVE)
  rig.run(6000, DRIVE)
  rig.scene.set_connected(False, rig.now, rig.wall())
  rig.scene.set_connected(True, rig.now, rig.wall())
  rig.pump()
  assert set(rig.sent) <= {START, OFF}, 'nothing lights up after a shutdown'


def test_a_module_that_comes_back_after_the_data_stopped_stays_dark():
  rig = driving()
  rig.scene.set_connected(False, rig.now, rig.wall())
  rig.run(4000)   # no vehicle data while the module is away
  rig.mark()
  rig.scene.set_connected(True, rig.now, rig.wall())
  rig.run(2000)
  assert rig.sent == [START, OFF], rig.levels()


def test_reverse_during_a_warning_ends_it_and_it_can_start_again():
  rig = driving()
  rig.run(2500, DRIVE, speed=62, limit=60)
  assert rig.scene.overspeed
  rig.feed({**DRIVE, 'gear': 'reverse'}, speed=62, limit=60)
  assert not rig.scene.overspeed and not rig.scene.requested_overspeed, 'hardAmbientOff ends the warning'
  rig.feed(DRIVE, speed=62, limit=60)
  rig.mark()
  rig.run(2500, DRIVE, speed=62, limit=60)
  assert rig.scene.overspeed and rig.last()[1] == color_packet(RED, ORANGE), 'warned again, not stuck in driving colors'


def test_a_profile_turned_back_on_while_driving_follows_the_light_again():
  rig = driving()
  rig.feed({**DRIVE, 'ambientOverride': {'mode': 'profile', 'profile': {**scene_module.DEFAULT_PROFILE, 'enabled': False}}})
  rig.run(1200, DRIVE)
  assert rig.sent[-1] == OFF
  rig.feed({**DRIVE, 'ambientOverride': {'mode': 'profile', 'profile': scene_module.DEFAULT_PROFILE}})
  rig.run(1200, DRIVE)
  lit(rig, 50, 60)
  rig.run(6000, DRIVE, brightness=2)
  lit(rig, 2, 60)


def test_ignition_off_with_a_door_change_is_not_a_hidden_exit_courtesy():
  rig = driving()
  command = manual('wayon-door', rig.wall())
  rig.feed({**DRIVE, 'doorOpen': True, 'ambientOverride': command})
  rig.feed({**PARKED, 'ambientOverride': command})   # door closed and ignition off in the same sample
  rig.run(2000, {**PARKED, 'ambientOverride': command})
  rig.feed({**PARKED, 'ambientOverride': {'mode': 'auto'}})
  rig.run(1500, PARKED)
  assert not rig.scene.exit_courtesy and rig.sent[-1] == OFF


def test_the_warning_ends_with_the_profile_fade():
  profile = {**scene_module.DEFAULT_PROFILE, 'timing': {'fadeMilliseconds': 4000}}
  rig = Rig(profile)
  rig.feed(DRIVE)
  rig.run(5000, DRIVE)
  rig.run(2500, DRIVE, speed=62, limit=60)
  assert rig.scene.overspeed
  rig.run(3500, DRIVE, speed=60, limit=60)
  assert not rig.scene.overspeed and rig.scene.fade_ms == 4000, 'beginRestoreFade uses the profile fade'
  rig.run(5000, DRIVE, speed=60, limit=60)
  lit(rig, 50, 60)


def test_a_night_brightness_change_during_a_warning_reaches_the_module():
  """Codex review 5: the 5 s brightness sync, running between two steady-warning checks, took the new value as sent."""
  rig = driving(brightness=3)
  rig.run(2500, DRIVE, brightness=3, speed=70, limit=60)
  assert rig.scene.overspeed and rig.scene.warning_started
  due = rig.scene.timers.due
  for _ in range(60):   # until the sync comes due right after the next feed
    if 200 < due['brightness_sync'] - rig.now <= 400:
      break
    rig.run(200, DRIVE, brightness=3, speed=70, limit=60)
  else:
    raise AssertionError('the brightness sync never came due')
  due['blink'] = due['brightness_sync'] + 30   # the steady check one worker tick after the sync
  rig.mark()
  rig.run(3000, DRIVE, brightness=2, speed=70, limit=60)
  assert rig.levels() and rig.levels()[-1][0] == 2, rig.levels()


def test_the_light_follows_the_camera_again_after_a_night_warning():
  """Codex review 6: a warning that ended between the sync and its next check left zone 1 at 2 % for good."""
  rig = driving(brightness=3)
  rig.run(2500, DRIVE, brightness=3, speed=70, limit=60)
  due = rig.scene.timers.due
  for _ in range(60):
    if 200 < due['brightness_sync'] - rig.now <= 400:
      break
    rig.run(200, DRIVE, brightness=3, speed=70, limit=60)
  else:
    raise AssertionError('the brightness sync never came due')
  due['blink'] = due['brightness_sync'] + 10_000   # no steady check before the warning ends
  rig.run(400, DRIVE, brightness=2, speed=70, limit=60)    # the sync sees 2 % first, nothing sends it
  rig.run(4000, DRIVE, brightness=2, speed=55, limit=60)   # the warning ends: the restore fade goes to 2 %
  assert not rig.scene.overspeed
  rig.mark()
  rig.run(12000, DRIVE, brightness=3, speed=55, limit=60)
  assert rig.scene.target[0] == 3 and rig.levels() and rig.levels()[-1][0] == 3, rig.levels()


def test_the_light_follows_the_camera_again_when_a_warning_ends_before_any_check():
  """Codex review 7: the reading fell to 2 %, the warning ended before its next check and before the next sync."""
  rig = driving(brightness=3)
  rig.run(2500, DRIVE, brightness=3, speed=70, limit=60)
  assert rig.scene.warning_started
  due = rig.scene.timers.due
  due['blink'] = due['brightness_sync'] = rig.now + 10_000   # neither comes before the warning ends
  rig.run(4000, DRIVE, brightness=2, speed=55, limit=60)
  assert not rig.scene.overspeed and rig.scene.target[0] == 2, 'the restore fade went to the new reading'
  rig.mark()
  rig.run(12000, DRIVE, brightness=3, speed=55, limit=60)
  assert rig.scene.target[0] == 3 and rig.levels() and rig.levels()[-1][0] == 3, rig.levels()
