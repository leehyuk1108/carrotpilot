"""Setting where the front windows are in the driver camera's picture (features/window_view.py, services/window_photo.py)."""
import asyncio
import io
import json
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import numpy as np
import pytest

from openpilot.selfdrive.carrot.cluster import cluster_window as W
from openpilot.selfdrive.carrot.server.services import window_photo as P

AREA = {side: [list(point) for point in corners] for side, corners in W.DEFAULT_AREA[(1344, 760)].items()}
AREA["left"][0] = [0.7, 0.3]


class FakeParams:
  def __init__(self, **values):
    self.values, self.puts = values, []

  def get(self, key):
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.values.get(key))

  def put(self, key, value):
    self.puts.append((key, value))
    self.values[key] = value

  put_bool = put


@pytest.fixture
def feature(monkeypatch):
  root = Path(__file__).resolve().parents[4]
  package = ModuleType("openpilot.selfdrive.carrot.server.features")   # not the package __init__ (BlueZ, D-Bus)
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, package.__name__, package)
  from openpilot.selfdrive.carrot.server.features import window_view as api
  params = FakeParams()
  monkeypatch.setattr(api, "_params", lambda: params)
  monkeypatch.setattr(api, "_photo", {"busy": False})

  def call(*requests):
    app = web.Application()
    api.register(app)

    async def one(client, method, path, body=None, headers=None):
      kwargs = {"data": body} if isinstance(body, bytes) else {"json": body} if body is not None else {}
      r = await client.request(method, path, headers=headers, **kwargs)
      raw = await r.read()
      return r.status, json.loads(raw) if r.content_type == "application/json" else raw, r.headers

    async def run():
      async with TestClient(TestServer(app)) as client:
        return await asyncio.gather(*(one(client, *request) for request in requests))
    return asyncio.run(run())
  return SimpleNamespace(api=api, params=params, call=call)


def test_the_page_gets_what_is_saved_and_the_usual_windows(feature):
  (status, body, _), = feature.call(("GET", "/api/window_view"))
  assert status == 200 and body["area"] is None
  assert set(body["usual"]) == set(body["lenses"]) == {"1344x760", "1928x1208"} and body["lenses"]["1344x760"] == [451.0, 0.028]
  feature.params.values[W.AREA_PARAM] = W.write_area(AREA)
  (_, body, _), = feature.call(("GET", "/api/window_view"))
  assert body["area"] == AREA


def test_an_area_is_saved_as_the_panel_reads_it_and_taken_back(feature):
  (status, body, _), = feature.call(("POST", "/api/window_view/area", AREA))
  assert status == 200 and body["area"] == AREA
  (key, text), = feature.params.puts
  assert key == W.AREA_PARAM and isinstance(text, str) and W.read_area(text)["left"][0] == (0.7, 0.3)
  (status, body, _), = feature.call(("POST", "/api/window_view/area", {"reset": True}))
  assert status == 200 and body["area"] is None and feature.params.values[W.AREA_PARAM] == ""


@pytest.mark.parametrize("body", [b"", b"[]", b"{}", {"left": AREA["left"]}, {**AREA, "right": [[0, 0]]}, {**AREA, "right": [[0, 0]] * 4},
                                  {**AREA, "right": [[0, 0], [2, 0], [1, 1], [0, 1]]}, {"reset": 1},
                                  {**AREA, "right": [[0.1, 0.1], [0.4, 0.4], [0.4, 0.1], [0.1, 0.4]]}])            # crosswise
def test_what_is_no_area_is_refused(feature, body):
  (status, answer, _), = feature.call(("POST", "/api/window_view/area", body))
  assert status == 400 and answer["error_code"] == "window_view_area" and not feature.params.puts


@pytest.mark.parametrize("path", ["/api/window_view/area", "/api/window_view/photo"])
@pytest.mark.parametrize("headers", [{"Origin": "http://elsewhere.example"}, {"Sec-Fetch-Site": "cross-site"}])
def test_no_other_site_may_use_it(feature, monkeypatch, path, headers):
  monkeypatch.setattr(feature.api, "_take_photo", lambda: pytest.fail("a picture for another site"))
  (status, _, _), = feature.call(("POST", path, AREA, headers))
  assert status == 403 and not feature.params.puts


def test_a_write_that_fails_is_told(feature, monkeypatch):
  monkeypatch.setattr(feature.params, "put", lambda key, value: None)
  (status, answer, _), = feature.call(("POST", "/api/window_view/area", AREA))
  assert status == 500 and answer["error_code"] == "window_view_save"


def test_one_picture_at_a_time(feature, monkeypatch):
  async def slow():
    await asyncio.sleep(0.2)
    return b'{"size": [1344, 760], "gain": 2.5}\n\xff\xd8picture\nmore'
  monkeypatch.setattr(feature.api, "_take_photo", slow)
  answers = sorted(feature.call(*[("POST", "/api/window_view/photo")] * 2), key=lambda answer: answer[0])
  assert [answer[0] for answer in answers] == [200, 409]
  _, picture, headers = answers[0]
  assert picture == b"\xff\xd8picture\nmore" and headers["X-Camera-Size"] == "1344x760" and headers["Cache-Control"] == "no-store"
  assert float(headers["X-Camera-Gain"]) == 2.5
  assert not feature.api._photo["busy"]


@pytest.mark.parametrize("program", ["raise SystemExit(1)", "print('no json')", "print('{}')"])
def test_no_picture_is_told_and_the_next_try_is_free(feature, monkeypatch, tmp_path, program):
  (tmp_path / "photo.py").write_text(program)
  monkeypatch.setattr(feature.api, "PHOTO", tmp_path / "photo.py")
  (status, answer, _), = feature.call(("POST", "/api/window_view/photo"))
  assert status == 503 and answer["error_code"] == "window_view_photo" and not feature.api._photo["busy"]


def test_a_picture_that_never_comes_is_given_up_and_the_camera_goes_off(feature, monkeypatch, tmp_path):
  off = tmp_path / "off"
  source = ("import signal, sys, time", "signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))",
            "try:", "  time.sleep(30)", "finally:", f"  open({str(off)!r}, 'w').close()", "")
  (tmp_path / "photo.py").write_text("\n".join(source))
  monkeypatch.setattr(feature.api, "PHOTO", tmp_path / "photo.py")
  monkeypatch.setattr(feature.api, "PHOTO_S", 1.0)
  (status, _, _), = feature.call(("POST", "/api/window_view/photo"))
  assert status == 503 and off.exists()


@pytest.mark.parametrize("viewed", [False, True])
def test_the_camera_goes_off_after_a_program_that_had_to_be_killed(feature, monkeypatch, tmp_path, viewed):
  """Left on, the car would not start to drive. Not when it was on before: the device's own driver view is open."""
  (tmp_path / "photo.py").write_text("import signal, time\nsignal.signal(signal.SIGTERM, signal.SIG_IGN)\ntime.sleep(30)\n")
  monkeypatch.setattr(feature.api, "PHOTO", tmp_path / "photo.py")
  monkeypatch.setattr(feature.api, "PHOTO_S", 1.0)
  monkeypatch.setattr(feature.api, "STOP_S", 0.3)
  feature.params.values["IsDriverViewEnabled"] = viewed
  (status, _, _), = feature.call(("POST", "/api/window_view/photo"))
  assert status == 503 and feature.params.puts == ([] if viewed else [("IsDriverViewEnabled", False)])


@pytest.mark.parametrize("viewed", [False, True])
def test_the_camera_goes_off_after_a_program_that_was_killed_by_others(feature, monkeypatch, tmp_path, viewed):
  """For its memory, or it crashed: it had no time to switch it off"""
  (tmp_path / "photo.py").write_text("import os, signal\nos.kill(os.getpid(), signal.SIGKILL)\n")
  monkeypatch.setattr(feature.api, "PHOTO", tmp_path / "photo.py")
  feature.params.values["IsDriverViewEnabled"] = viewed
  (status, _, _), = feature.call(("POST", "/api/window_view/photo"))
  assert status == 503 and feature.params.puts == ([] if viewed else [("IsDriverViewEnabled", False)])


# --- the program that takes it ------------------------------------------------------------------------------------------------
class Camera:
  def __init__(self, params, starts=2, pictures=100):
    self.params, self.starts, self.pictures, self.seen = params, starts, pictures, []

  def connect(self, blocking):
    self.starts -= 1
    return self.starts < 0

  def recv(self, timeout):
    self.seen.append(self.params.get_bool(P.VIEW))
    self.pictures -= 1
    if self.pictures < 0:
      return None
    width, height, stride = 64, 32, 80
    data = np.full(stride * (height + 4) + stride * height // 2, 128, np.uint8)
    data[:stride * height].reshape(height, stride)[:, :width] = 90
    data[:stride * height].reshape(height, stride)[:, width:] = 255   # beside the picture
    return SimpleNamespace(width=width, height=height, stride=stride, uv_offset=stride * (height + 4), data=data)


def clock():
  now = [0.0]

  def sleep(seconds):
    now[0] += seconds

  def read():
    now[0] += 0.05
    return now[0]
  return {"clock": read, "sleep": sleep}


def test_the_program_is_told_whether_the_view_was_on(feature, monkeypatch, tmp_path):
  """Only one of the two asks: they found it differently when the driver just then closed it, and it was left on (Codex, 2026-12-28)"""
  (tmp_path / "photo.py").write_text("import json, sys\nprint(json.dumps({'size': [len(sys.argv), 1]}))\n")
  monkeypatch.setattr(feature.api, "PHOTO", tmp_path / "photo.py")
  for viewed, told in ((False, "1x1"), (True, "2x1")):
    feature.params.values["IsDriverViewEnabled"] = viewed
    (status, _, headers), = feature.call(("POST", "/api/window_view/photo"))
    assert status == 200 and headers["X-Camera-Size"] == told and not feature.params.puts


@pytest.mark.parametrize("puts", [1, 2])                                 # on, and off again
def test_the_camera_goes_off_when_the_program_is_ended_while_it_switches_it(puts):
  params = FakeParams()

  def ended(key, value):
    FakeParams.put_bool(params, key, value)
    if len(params.puts) == puts:
      raise SystemExit(1)                                               # what SIGTERM does
  params.put_bool = ended
  with pytest.raises(SystemExit):
    P.take(params, lambda: Camera(params), **clock())
  assert params.puts == [(P.VIEW, True), (P.VIEW, False)]


@pytest.mark.parametrize("values, viewed, switched", [({}, False, True), ({"IsOnroad": True}, False, False), ({P.VIEW: True}, True, False)])
def test_the_camera_is_left_as_it_was(values, viewed, switched):
  params = FakeParams(**values)
  camera = Camera(params)
  y, uv, width, height = P.take(params, lambda: camera, viewed=viewed, **clock())
  assert (width, height) == (64, 32) and y.shape == (32, 64) and uv.shape == (16, 64) and int(y.max()) == 90
  assert params.puts == ([(P.VIEW, True), (P.VIEW, False)] if switched else [])
  assert (len(camera.seen) > 5) is switched                             # its light has settled


@pytest.mark.parametrize("camera", [{"starts": 10 ** 6}, {"pictures": 0}])
def test_a_camera_without_a_picture_goes_off_as_well(camera):
  params = FakeParams()
  with pytest.raises(TimeoutError):
    P.take(params, lambda: Camera(params, **camera), **clock())
  assert params.puts[-1] == (P.VIEW, False)


@pytest.mark.parametrize("starts", [0, 30])
def test_a_drive_that_begins_meanwhile_gets_its_camera_back(starts):
  """Driver monitoring does not watch the driver while the driver view is on"""
  params = FakeParams()

  class Starts(Camera):
    def connect(self, blocking):
      params.values["IsOnroad"] = True
      return super().connect(blocking)
  camera = Starts(params, starts=starts)
  with pytest.raises(RuntimeError):
    P.take(params, lambda: camera, **clock())
  assert params.puts == [(P.VIEW, True), (P.VIEW, False)] and len(camera.seen) == 0 and camera.starts >= starts - 1


@pytest.mark.parametrize("starts, pictures", [(10 ** 6, 100), (0, 10 ** 6)])
def test_the_camera_goes_off_as_soon_as_the_car_is_switched_on(starts, pictures):
  """The drive does not begin while the driver view is on, so IsOnroad never tells: Codex, 2026-12-28"""
  params, times, on = FakeParams(), clock(), []

  def ignited():
    on.append(times["clock"]())
    return len(on) > 4
  with pytest.raises(RuntimeError):
    P.take(params, lambda: Camera(params, starts=starts, pictures=pictures), ignited, **{**times, "settle": 60.0})
  assert params.puts == [(P.VIEW, True), (P.VIEW, False)] and len(on) == 5 and on[-1] < 2.0
  params = FakeParams()
  with pytest.raises(RuntimeError):
    P.take(params, lambda: pytest.fail("no camera is needed"), lambda: True, **clock())
  assert not params.puts                                                # it is on already, and the drive about to begin


def test_the_picture_has_its_colours_and_a_dark_one_is_made_lighter():
  image = pytest.importorskip("PIL.Image")
  y, uv = np.full((32, 64), 40, np.uint8), np.full((16, 64), 128, np.uint8)
  uv[:, 1::2] = 150                                                     # V: red
  data, gain = P.jpeg(y, uv, 64, 32)
  picture = image.open(io.BytesIO(data))
  assert gain == 4.0
  red, green, blue = np.asarray(picture)[16, 32].astype(int)
  assert picture.size == (64, 32) and red > 150 and red > green + 60 and red > blue + 60
  wide = image.open(io.BytesIO(P.jpeg(np.full((1208, 1928), 200, np.uint8), np.full((604, 1928), 128, np.uint8), 1928, 1208)[0]))
  assert wide.size == (1400, 877)
