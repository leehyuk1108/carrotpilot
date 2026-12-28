#!/usr/bin/env python3
"""One picture of the comma's driver camera as a JPEG, for setting where the windows are (features/window_view.py). It is written to
stdout: a line of JSON with the camera's size, then the picture. Nothing is kept.

A program of its own: waiting for the camera holds Python up, and with it the whole web server. On the road the camera runs anyway. In a
parked car it is switched on for a few seconds as the device's own driver view does (IsDriverViewEnabled), and off again, whatever happens.
"""
import io
import json
import signal
import sys
import time

VIEW = "IsDriverViewEnabled"
START_S, SETTLE_S, FRAME_MS = 15.0, 1.6, 500   # until the camera is there; for its exposure; for one picture
WIDEST = 1400


def jpeg(y, uv, width: int, height: int) -> tuple[bytes, float]:
  """y, uv: the rows of an NV12 picture, BT.601 in limited range. A dark one is brightened: it is there to find the windows' edges in.
  And how much brighter it is than it was."""
  import numpy as np
  from PIL import Image
  luma = (y.astype(np.float32) - 16.0) * (255.0 / 219.0)
  gain = min(4.0, max(1.0, 235.0 / max(1.0, float(np.percentile(luma[::8, ::8], 97)))))
  chroma = np.clip((uv.astype(np.float32) - 128.0) * (gain * 255.0 / 224.0) + 128.0, 0.0, 255.0).astype(np.uint8)
  planes = [Image.fromarray(np.clip(luma * gain, 0.0, 255.0).astype(np.uint8))]
  planes += [Image.fromarray(np.ascontiguousarray(chroma[:, n::2])).resize((width, height), Image.Resampling.BILINEAR) for n in (0, 1)]
  picture = Image.merge("YCbCr", planes)
  if width > WIDEST:
    picture = picture.resize((WIDEST, round(height * WIDEST / width)))
  out = io.BytesIO()
  picture.save(out, "JPEG", quality=85)
  return out.getvalue(), gain


def grab(client, clock=time.monotonic, sleep=time.sleep, settle: float = SETTLE_S, check=lambda: None):
  """(rows of Y, rows of UV, width, height) of the first picture after settle seconds of them. check: asked all along, ends it by an error"""
  import numpy as np
  end = clock() + START_S
  while not client.connect(False):
    check()
    if clock() > end:
      raise TimeoutError("the driver camera did not start")
    sleep(0.1)
  end, ready = clock() + settle + START_S / 4, clock() + settle
  while clock() < end:
    check()
    buf = client.recv(FRAME_MS)
    if buf is None or clock() < ready:
      continue
    width, height, stride, offset = buf.width, buf.height, buf.stride, buf.uv_offset
    data = np.array(buf.data, np.uint8)
    return data[:stride * height].reshape(height, stride)[:, :width], \
      data[offset:offset + stride * (height // 2)].reshape(height // 2, stride)[:, :width], width, height
  raise TimeoutError("no picture from the driver camera")


def take(params, make_client, ignited=lambda: False, viewed: bool = False, **timing):
  """The picture, with the camera left as it was. ignited: whether the car is switched on. The drive does not begin while the driver view is on
  (hardwared's not_driver_view), so it is no use to wait for IsOnroad: it is given up as soon as the car is. viewed: the driver view was on
  before, as the one who started this found it: he switches it off should this be killed, so the two must not find it differently."""
  if params.get_bool("IsOnroad") or viewed:   # it runs: for the driving, or for the device's own screen
    return grab(make_client(), **{"settle": 0.0, **timing})

  def check():                               # begun in the same moment: driver monitoring must not take it for the driver view
    if params.get_bool("IsOnroad") or ignited():
      raise RuntimeError("the drive begins")
  check()
  try:                                       # one who ends it does so at any moment
    params.put_bool(VIEW, True)
    check()
    return grab(make_client(), check=check, **timing)
  finally:
    params.put_bool(VIEW, False)


def main() -> None:
  signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))      # through the finally above
  from msgq.visionipc import VisionIpcClient, VisionStreamType
  from openpilot.cereal import messaging
  from openpilot.common.params import Params
  sm = messaging.SubMaster(["pandaStates"])

  def ignited() -> bool:                     # as hardwared tells it
    sm.update(0)
    return any(panda.ignitionLine or panda.ignitionCan for panda in sm["pandaStates"])
  sm.update(1000)                            # ten a second come; without any hardwared does not let the drive begin either
  y, uv, width, height = take(Params(), lambda: VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_DRIVER, True), ignited,
                              viewed="viewed" in sys.argv[1:])
  picture, gain = jpeg(y, uv, width, height)
  sys.stdout.buffer.write(json.dumps({"size": [width, height], "gain": round(gain, 3)}).encode() + b"\n" + picture)


if __name__ == "__main__":
  main()
