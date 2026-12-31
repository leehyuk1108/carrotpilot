from openpilot.cereal import car
from openpilot.cereal import messaging
from openpilot.cereal.messaging import SubMaster, PubMaster
from openpilot.selfdrive.ui.soundd import (
  SELFDRIVE_STATE_TIMEOUT,
  Soundd,
  check_selfdrive_timeout_alert,
  resolve_sound_path,
  sound_list,
  dm_warning_volume,
)

import os
import time
import wave
import numpy as np
import pytest
from types import SimpleNamespace

from openpilot.common.basedir import BASEDIR

AudibleAlert = car.CarControl.HUDControl.AudibleAlert


class _SoundSubMaster:
  def __init__(self, countdown, *, selfdrive_updated=False, carrot_updated=True):
    self.updated = {"selfdriveState": selfdrive_updated, "carrotMan": carrot_updated, "userBookmark": False}
    self.services = {
      "selfdriveState": SimpleNamespace(alertSound=SimpleNamespace(raw=AudibleAlert.none), alertType=""),
      "carrotMan": SimpleNamespace(leftSec=countdown),
    }

  def __getitem__(self, service):
    return self.services[service]


class TestSoundd:
  @pytest.mark.parametrize('name', ['driverDistracted', 'driverUnresponsive'])
  @pytest.mark.parametrize('volume', [0., 0.05, 0.69, 0.7, 0.85, 1., 1.5])
  @pytest.mark.parametrize('stage', [2, 3])
  def test_dm_warning_gain_reaches_pcm_even_with_user_mute(self, name, volume, stage):
    soundd = Soundd.__new__(Soundd)
    alert = AudibleAlert.promptDistracted if stage == 2 else AudibleAlert.warningImmediate
    soundd.current_alert = AudibleAlert.none
    soundd.current_alert_type = ''
    soundd.current_sound_frame = 0
    soundd.current_volume = volume
    samples = np.array([0.1, -0.3, 0.2, -0.4], dtype=np.float32)
    soundd.loaded_sounds = {alert: samples}
    sm = _SoundSubMaster(0, selfdrive_updated=True)
    sm['selfdriveState'].alertSound.raw = alert
    sm['selfdriveState'].alertType = f'{name}{stage}/permanent'
    soundd.get_audible_alert(sm)
    expected = max(0.7, volume) if stage == 2 else 1.
    np.testing.assert_allclose(soundd.get_sound_data(4), samples * expected)

  @pytest.mark.parametrize('volume', [0., 0.2, 0.9, 1.5])
  @pytest.mark.parametrize('alert', [AudibleAlert.promptDistracted, AudibleAlert.warningImmediate, AudibleAlert.prompt])
  def test_non_dm_sounds_keep_normal_volume(self, volume, alert):
    assert dm_warning_volume(alert, '', volume) == volume
    assert dm_warning_volume(alert, 'controlsMismatch/immediateDisable', volume) == volume
    assert dm_warning_volume(alert, 'driverDistracted1/permanent', volume) == volume

  @pytest.mark.parametrize('volume', [0., 0.2, 0.9])
  def test_brake_not_responding_is_always_loud(self, volume):
    assert dm_warning_volume(AudibleAlert.stopStop, 'brakeNoResponse/permanent', volume) == 1.0
    assert dm_warning_volume(AudibleAlert.stopStop, 'fcw/permanent', volume) == volume

  @pytest.mark.parametrize("check", ["overtakeLeftCheck/warning", "overtakeReturnCheck/warning", "userBookmark/permanent"])
  def test_blindspot_prompt_interrupts_mirror_check_with_same_wav(self, check):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert, soundd.current_alert_type, soundd.bookmark_saved = AudibleAlert.none, "", True
    soundd.current_sound_frame, soundd.current_volume = 0, .2
    soundd.loaded_sounds = {AudibleAlert.prompt: np.ones(4, dtype=np.float32)}
    for name in (check, "laneChangeBlocked/warning"):
      soundd.update_alert(AudibleAlert.prompt, name)
      np.testing.assert_allclose(soundd.get_sound_data(4), .2)
      soundd.update_alert(AudibleAlert.prompt, name)
      np.testing.assert_allclose(soundd.get_sound_data(4), 0.)

  @pytest.mark.parametrize("shown", ["userBookmark/permanent", "laneChangeBlocked/warning"])
  def test_another_bookmark_sounds_again_while_the_notice_of_the_last_shows(self, shown):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert, soundd.current_alert_type = AudibleAlert.none, ""
    soundd.current_sound_frame, soundd.current_volume = 0, .2
    soundd.loaded_sounds = {AudibleAlert.prompt: np.ones(4, dtype=np.float32)}
    sm = _SoundSubMaster(0, selfdrive_updated=True)
    sm['selfdriveState'].alertSound.raw, sm['selfdriveState'].alertType = AudibleAlert.prompt, shown
    for bookmark, volume in ((True, .2), (False, 0.), (True, .2 if shown.startswith("userBookmark") else 0.), (False, 0.)):
      sm.updated["userBookmark"] = bookmark
      soundd.get_audible_alert(sm)
      np.testing.assert_allclose(soundd.get_sound_data(4), volume)

  @pytest.mark.parametrize("warning", [AudibleAlert.prompt, AudibleAlert.warningSoft])     # the same WAV, and another one
  @pytest.mark.parametrize("steps", [
    [("w", 0, 1), ("w", 0, 0), ("b", 1, 1), ("b", 0, 0)],                                  # as a warning ends
    [("w", 0, 1), ("w", 1, 0), ("b", 0, 1), ("b", 0, 0)],                                  # saved while the warning still shows
    [("", 1, 0), ("b", 0, 1), ("b", 0, 0), ("w", 0, 1), ("w", 0, 0), ("b", 0, 0), ("b", 0, 0)],     # only the notice is back
    [("b", 1, 1), ("w", 0, 1), ("b", 0, 0), ("b", 1, 1), ("b", 0, 0)],                     # back, and then another one
    [("b", 1, 1), ("w", 0, 1), ("w", 1, 0), ("b", 0, 1), ("w", 0, 1), ("b", 0, 0)],        # another one behind the warning
    [("b", 1, None), ("b", 0, None), ("w", 0, 1), ("w", 0, 0), ("b", 0, 1), ("b", 0, 0), ("w", 0, 1), ("b", 0, 0)],     # the warning is faster
  ])
  def test_each_bookmark_sounds_once(self, steps, warning):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert, soundd.current_alert_type, soundd.bookmark_saved = AudibleAlert.none, "", False
    soundd.current_sound_frame, soundd.current_volume = 0, .2
    soundd.loaded_sounds = {AudibleAlert.prompt: np.ones(4, dtype=np.float32), warning: np.ones(4, dtype=np.float32)}
    sm = _SoundSubMaster(0, selfdrive_updated=True)
    alerts = {"": (AudibleAlert.none, ""), "w": (warning, "radarStationaryLead/warning"), "b": (AudibleAlert.prompt, "userBookmark/permanent")}
    heard = []
    for shown, saved, sound in steps:
      sm['selfdriveState'].alertSound.raw, sm['selfdriveState'].alertType = alerts[shown]
      sm.updated["userBookmark"] = bool(saved)
      soundd.get_audible_alert(sm)
      heard.append(None if sound is None else int(soundd.get_sound_data(4).any()))      # None: the audio device has not asked yet
    looped = warning != AudibleAlert.prompt      # until it ends
    assert heard == [1 if looped and shown == "w" else sound for shown, _, sound in steps]

  def test_another_bookmark_is_not_taken_for_the_one_that_still_sounds(self):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert, soundd.current_alert_type, soundd.bookmark_saved = AudibleAlert.none, "", False
    soundd.current_sound_frame, soundd.current_volume, soundd.selfdrive_timeout_alert = 0, 1., False
    soundd.loaded_sounds = {AudibleAlert.prompt: np.arange(1, 9, dtype=np.float32)}
    sm = _SoundSubMaster(0, selfdrive_updated=True)
    sm['selfdriveState'].alertSound.raw, sm['selfdriveState'].alertType = AudibleAlert.prompt, "userBookmark/permanent"
    heard = []
    for saved in (True, True, False, False):
      sm.updated["userBookmark"] = saved
      if saved and heard:      # it comes before the next state, and the audio device asks in between
        soundd.bookmark_saved = True
        heard += soundd.get_sound_data(4).tolist()
      soundd.get_audible_alert(sm)
      heard += soundd.get_sound_data(4).tolist()
    assert heard == [1, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 6, 7, 8, 0, 0, 0, 0]

  def test_a_lane_change_sounds_once_however_long_its_message_shows(self):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert, soundd.current_alert_type, soundd.current_sound_frame, soundd.current_volume = AudibleAlert.none, "", 0, 1.
    soundd.loaded_sounds = {AudibleAlert.laneChange: np.arange(1, 5, dtype=np.float32)}
    heard = []
    for alert in [AudibleAlert.laneChange] * 5 + [AudibleAlert.none] + [AudibleAlert.laneChange] * 3:
      soundd.update_alert(alert, "modelLaneChange/permanent")
      heard += soundd.get_sound_data(2).tolist()
    assert heard == [1, 2, 3, 4] + [0] * 8 + [1, 2, 3, 4, 0, 0]

  def test_a_reused_wav_does_not_inherit_dm_gain(self):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert = AudibleAlert.none
    soundd.current_alert_type = ''
    soundd.current_sound_frame = 0
    soundd.loaded_sounds = {AudibleAlert.promptDistracted: np.ones(4, dtype=np.float32)}
    soundd.current_volume = 0.1
    soundd.update_alert(AudibleAlert.promptDistracted, 'driverDistracted2/permanent')
    soundd.update_alert(AudibleAlert.none)
    # Still finish the existing sound using its original DM floor.
    np.testing.assert_allclose(soundd.get_sound_data(4), .7)
    sm = _SoundSubMaster(100, selfdrive_updated=True)
    sm['selfdriveState'].alertSound.raw, sm['selfdriveState'].alertType = AudibleAlert.promptDistracted, 'laneChange/warning'
    soundd.get_audible_alert(sm)
    assert soundd.current_alert_type == 'laneChange/warning'
    np.testing.assert_allclose(soundd.get_sound_data(4), .1)

  def test_nothing_counts_down_to_a_turn_or_a_camera(self):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert, soundd.current_alert_type, soundd.current_sound_frame, soundd.selfdrive_timeout_alert = AudibleAlert.none, '', 0, False
    for seconds in (100, 11, *range(10, -1, -1), 100):
      soundd.get_audible_alert(_SoundSubMaster(seconds, selfdrive_updated=True))
      assert soundd.current_alert == AudibleAlert.none

  def test_missing_sound_asset_falls_back_to_english_prompt(self, tmp_path):
    sound_dir = tmp_path / "sounds"
    fallback_dir = tmp_path / "sounds_eng"
    sound_dir.mkdir()
    fallback_dir.mkdir()
    prompt_path = fallback_dir / "prompt.wav"
    prompt_path.touch()

    assert resolve_sound_path(str(sound_dir), str(fallback_dir), "missing.wav") == str(prompt_path)

  def test_radar_alert_sound_assets(self):
    expected = {
      AudibleAlert.radarCutin: ("prompt.wav", 0.356),
      AudibleAlert.systemReady: ("prompt.wav", 0.356),
    }
    sound_dir = os.path.join(BASEDIR, "openpilot", "selfdrive", "assets", "sounds_eng")

    for alert, (filename, duration) in expected.items():
      assert sound_list[alert][:2] == (filename, 1)
      with wave.open(os.path.join(sound_dir, filename), "rb") as sound:
        assert sound.getnchannels() == 1
        assert sound.getsampwidth() == 2
        assert sound.getframerate() == 48000
        assert abs(sound.getnframes() / sound.getframerate() - duration) < 0.001

  def test_ready_chime_plays_once_and_warning_interrupts_it(self):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert = AudibleAlert.none
    soundd.current_alert_type = ''
    soundd.current_sound_frame = 0
    soundd.current_volume = 0.2
    soundd.loaded_sounds = {
      AudibleAlert.systemReady: np.ones(4, dtype=np.float32),
      AudibleAlert.warningImmediate: np.ones(4, dtype=np.float32),
    }
    soundd.update_alert(AudibleAlert.systemReady, 'systemReady/permanent')
    soundd.update_alert(AudibleAlert.none)
    np.testing.assert_allclose(soundd.get_sound_data(4), .2)
    np.testing.assert_allclose(soundd.get_sound_data(4), 0.)
    soundd.update_alert(AudibleAlert.none)
    soundd.update_alert(AudibleAlert.systemReady, 'systemReady/permanent')
    soundd.get_sound_data(1)
    soundd.update_alert(AudibleAlert.warningImmediate, 'driverDistracted3/permanent')
    np.testing.assert_allclose(soundd.get_sound_data(4), 1.)

  def test_completed_one_shot_alert_returns_to_none(self):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert = AudibleAlert.radarCutin
    soundd.current_sound_frame = 10
    soundd.loaded_sounds = {AudibleAlert.radarCutin: [0] * 10}

    soundd.update_alert(AudibleAlert.none)

    assert soundd.current_alert == AudibleAlert.none
    assert soundd.current_sound_frame == 0

  def test_unsupported_alert_is_ignored(self):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert = AudibleAlert.none
    soundd.current_sound_frame = 0
    soundd.loaded_sounds = {}

    soundd.update_alert(AudibleAlert.radarStationaryLead)

    assert soundd.current_alert == AudibleAlert.none

  def test_check_selfdrive_timeout_alert(self):
    sm = SubMaster(['selfdriveState'])
    pm = PubMaster(['selfdriveState'])

    for _ in range(100):
      cs = messaging.new_message('selfdriveState')
      cs.selfdriveState.enabled = True

      pm.send("selfdriveState", cs)

      time.sleep(0.01)

      sm.update(0)

      assert not check_selfdrive_timeout_alert(sm)

    for _ in range(SELFDRIVE_STATE_TIMEOUT * 110):
      sm.update(0)
      time.sleep(0.01)

    assert check_selfdrive_timeout_alert(sm)

  # TODO: add test with micd for checking that soundd actually outputs sounds

