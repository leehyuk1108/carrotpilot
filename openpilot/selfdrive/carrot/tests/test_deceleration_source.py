import pytest

from openpilot.selfdrive.carrot.deceleration_source import external_navigation_connected


@pytest.mark.parametrize(("remote", "connected", "expected"), [
  (None, False, False),
  ("", False, False),
  ("  ", False, False),
  ("192.0.2.1", False, True),
  ("", True, True),
])
def test_external_navigation_legacy_call_is_unchanged(remote, connected, expected):
  assert external_navigation_connected(remote, connected) is expected


@pytest.mark.parametrize("remote", ["", "192.0.2.1"])
@pytest.mark.parametrize("connected", [False, True])
@pytest.mark.parametrize("active", [False, True])
def test_navdy_selection_requires_its_own_fresh_navigation(remote, connected, active):
  assert external_navigation_connected(
    remote, connected, external_navigation_source="navdy", external_navigation_active=active,
  ) is active


@pytest.mark.parametrize(("remote", "connected", "active", "expected"), [
  ("", False, False, False),
  ("", False, True, True),
  ("192.0.2.1", False, False, True),
  ("", True, False, True),
])
def test_network_selection_preserves_existing_fallbacks(remote, connected, active, expected):
  assert external_navigation_connected(
    remote, connected, external_navigation_source="network", external_navigation_active=active,
  ) is expected


@pytest.mark.parametrize('cameras,floor,taken_from,expected', [
  ([], None, '', (250., '')),
  ([(40., 'vturn'), (30., 'bump'), (35., 'atc')], None, '', (250., '')),   # left to the model
  ([(79.77, 'cam:n'), (90., 'hda')], None, '', (79., 'cam')),               # whole km/h, as desiredSpeed
  ([(63., 'hda'), (40., 'vturn')], 84., 'vturn', (63., 'hda')),            # a curve's floor lifts no camera
  ([(63., 'cam'), (38.9, 'bump')], 84., 'bump', (63., 'cam')),             # nor a bump's
  ([(63., 'cam')], 84., 'cam', (63., 'cam')),                              # nor ever a camera, section or police
  ([(63., 'hda'), (90., 'cam')], 84., 'hda', (84., 'gas')),                # the car's camera in mode 2
  ([(63., 'hda'), (70., 'section')], 84., 'hda', (70., 'section')),
  ([(30., 'school'), (31.5, 'hda')], 54., 'school', (54., 'gas')),         # one stock warning, two candidates
  ([(63., 'hda')], 50., 'hda', (63., 'hda')),                              # a floor under the camera lifts nothing
])
def test_e2e_speed_camera_cap(cameras, floor, taken_from, expected):
  # Codex review 2026-12-21
  from openpilot.selfdrive.carrot.deceleration_source import e2e_speed_camera_cap
  assert e2e_speed_camera_cap(cameras, floor, taken_from) == expected


def test_speed_camera_pick_prefers_the_published_cap():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.carrot.deceleration_source import speed_camera_pick
  cand = [NS(source='cam', speedKph=50.)]
  assert speed_camera_pick(None) == (250., '')
  assert speed_camera_pick(NS(decelerationCandidates=cand, speedCameraKph=63.6, speedCameraSource='cam')) == (63., 'cam')
  assert speed_camera_pick(NS(decelerationCandidates=cand, speedCameraKph=84., speedCameraSource='gas')) == (84., 'gas')
  assert speed_camera_pick(NS(decelerationCandidates=cand, speedCameraKph=250., speedCameraSource='')) == (250., '')
  # logs from before the published cap: the lowest camera candidate, no floor
  assert speed_camera_pick(NS(decelerationCandidates=cand, speedCameraKph=0., speedCameraSource='')) == (50., 'cam')
  assert speed_camera_pick(NS(decelerationCandidates=cand)) == (50., 'cam')
