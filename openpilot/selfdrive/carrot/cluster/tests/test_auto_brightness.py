from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cluster_live import HudAmbientLight, OpenpilotLiveSource
from openpilot.selfdrive.carrot.cluster.main import (
    ClusterHudBrightnessParamReader, cluster_camera_brightness, resolved_usb_brightness,
)


def reader_for(values):
    reader = ClusterHudBrightnessParamReader()
    # Both an old JetLink host and an uninitialized Params store can return zero for a missing key.
    reader._params = SimpleNamespace(get_int=lambda key: values.get(key, 0))
    return reader


def test_default_camera_and_vehicle_fallback_stay_warm_across_live_changes():
    settings = {}
    reader = reader_for(settings)
    sensor = HudAmbientLight()
    level = 256
    camera = cluster_camera_brightness()
    live = SimpleNamespace(vehicle_brightness_percent=lambda now: sensor.sample(level, now),
                           wide_camera_exposure=lambda: (2.4, frame))

    def sample(t):
        return resolved_usb_brightness(reader.read(), live, auto_enabled=True, reader=reader, camera=camera, now=t)

    for frame in range(61):
        result = sample(frame / 10)
    assert (result, reader.active_source) == (40, "camera")
    settings.update(ClusterHudBrightnessSource=1, ClusterHudVehicleBrightnessScale=150,
                    ClusterHudCameraBrightnessScale=50)
    assert (sample(6.5), reader.active_source) == (45, "vehicle")
    level = 0
    assert (sample(6.6), reader.active_source) == (20, "camera")
    level = 500
    assert (sample(6.7), reader.active_source) == (100, "vehicle")
    settings["ClusterHudBrightnessSource"] = 0
    assert (sample(7.0), reader.active_source) == (20, "camera")


def test_auto_limits_after_scaling_and_manual_override():
    settings = dict(ClusterHudBrightnessSource=1, ClusterHudAutoBrightnessMin=20,
                    ClusterHudAutoBrightnessMax=70, ClusterHudVehicleBrightnessScale=150)
    reader = reader_for(settings)
    light = 50
    live = SimpleNamespace(vehicle_brightness_percent=lambda now: light)

    def sample(t):
        return resolved_usb_brightness(reader.read(), live, auto_enabled=True, reader=reader, now=t)

    assert sample(0) == 70
    settings["ClusterHudVehicleBrightnessScale"] = 10
    assert sample(1) == 20
    settings["ClusterHudAutoBrightnessMin"] = 90
    assert sample(2) == 70
    for fixed in (1, 100):
        settings["ClusterHudBrightness"] = fixed
        assert sample(3) == fixed


def test_no_sources_at_startup_respects_limits_without_scaling_theme():
    reader = reader_for(dict(ClusterHudBrightnessSource=1, ClusterHudCameraBrightnessScale=200,
                             ClusterHudVehicleBrightnessScale=200, ClusterHudAutoBrightnessMax=45))
    for theme, expected in (("light", 45), ("dark", 20)):
        assert resolved_usb_brightness(0, None, auto_enabled=True, reader=reader, theme_mode=theme, now=0) == expected
        assert reader.active_source == "theme"


@pytest.mark.parametrize("level,expected", [(0, None), (255, None), (256, 30), (317, 65), (500, 100),
                                             (1022, 100), (1023, None), (None, None)])
def test_vehicle_sensor_curve(level, expected):
    assert HudAmbientLight().sample(level, 0) == expected


def test_vehicle_sensor_filter_uses_elapsed_time_and_resets_after_loss():
    sensor = HudAmbientLight()
    assert sensor.sample(256, 0) == 30
    assert sensor.sample(500, 0.01) == 30
    assert sensor.sample(500, 0.8) == 74
    assert sensor.sample(256, 3) == 30
    assert sensor.sample(0, 3.1) is None
    assert sensor.sample(500, 3.2) == 100


def test_live_source_rejects_invalid_or_stale_car_state():
    live = object.__new__(OpenpilotLiveSource)
    live._ambient = HudAmbientLight()
    car = SimpleNamespace(stockAmbientLevel=256, canValid=True, canTimeout=False)
    live._service_data = lambda service: car
    live.sm = SimpleNamespace(alive={"carState": True}, valid={"carState": True})
    assert live.vehicle_brightness_percent(0) == 30
    for state in (live.sm.alive, live.sm.valid):
        state["carState"] = False
        assert live.vehicle_brightness_percent(0.1) is None
        state["carState"] = True
    car.canValid = False
    assert live.vehicle_brightness_percent(0.2) is None
    car.canValid, car.canTimeout = True, True
    assert live.vehicle_brightness_percent(0.3) is None
    car.canTimeout = False
    del car.stockAmbientLevel
    assert live.vehicle_brightness_percent(0.4) is None
