import sys
import ast
from types import SimpleNamespace
from pathlib import Path

import usb.core
import usb.util
import pytest

CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

from cluster_usb_display import (
  TURZX_BRIGHTNESS_COMMAND_MAX,
  USBGPU_H264_CHUNK_GAP_S,
  USBGPU_H264_MAX_CHUNK_SIZE,
  TuringUsbDisplay,
  _transparent_h264_overlay_png,
)


@pytest.mark.parametrize('failure', [RuntimeError, KeyboardInterrupt])
def test_connection_and_panel_clear_before_encoder_teardown_can_fail(failure):
  tree = ast.parse((CLUSTER_DIR / 'main.py').read_text(encoding='utf8'))
  cleanup = next(n.finalbody for n in ast.walk(tree) if isinstance(n, ast.Try) and
                 any('scheduler.update(False' in ast.unparse(s) for s in n.finalbody))
  calls = []
  def encoder_close():
    calls.append('encoder.close')
    raise failure('encoder failure')
  noop = SimpleNamespace(close=lambda: None)
  scope = dict(previous_gc_thresholds=None,
               restore_gc_after_run=lambda _: calls.append('gc.restore'),
               usb_display=SimpleNamespace(close=lambda: calls.append('display.close')),
               _set_cluster_hud_connected=lambda value: calls.append(value),
               darken=lambda _: calls.append('display.dark'),
               stop_signals=SimpleNamespace(restore=lambda: None, finish=lambda: calls.append('signals.finish')),
               scheduler=SimpleNamespace(update=lambda *a, **kw: None),
               h264_pipeline=SimpleNamespace(encoder_pid=None, close=encoder_close),
               gc_hook=None, network_address_provider=noop,
               cluster_core_usage_sampler=None,
               renderer=SimpleNamespace(release_nv12_dmabuf_output=lambda: calls.append('dmabuf.release'),
                                        close=lambda: calls.append('renderer.close')),
               usb_pipeline=None, controller=None, route_tools_window=None,
               route_source=None, live_source=None, navi_source=None)
  with pytest.raises(failure, match='encoder failure'):
    exec(compile(ast.Module(body=cleanup, type_ignores=[]), '<HUD cleanup>', 'exec'), scope)
  assert calls == ['gc.restore', False, 'display.dark', 'dmabuf.release', 'encoder.close', 'renderer.close', 'display.close',
                   'signals.finish']


def successful_response(command_id: int) -> bytes:
  return bytes((command_id, 0xC8)) + bytes(510)


@pytest.fixture
def direct_panel(monkeypatch):
  panel = TuringUsbDisplay(brightness=0, display_fps=0, expected_product_id=0x0092)
  events, replies = [], []

  def read(_size, timeout):
    assert timeout == 100
    item = replies.pop(0)
    if isinstance(item, BaseException):
      raise item
    return item

  def connect():
    panel.dev, panel.dev_pid = object(), 0x0092
    panel._ep_in = SimpleNamespace(read=read)
    panel._ep_out = SimpleNamespace(write=lambda pkt, timeout: events.append((pkt[0], pkt[8], timeout)))

  monkeypatch.setattr('cluster_usb_display.sys.platform', 'linux')
  monkeypatch.setattr('cluster_usb_display._usbgpu_reset_protected', lambda: False)
  monkeypatch.setattr('cluster_usb_display._usbgpu_transfer_active', lambda: False)
  monkeypatch.setattr('cluster_usb_display._set_cluster_hud_connected', lambda value: events.append(('connected', value)))
  monkeypatch.setattr('cluster_usb_display.time.sleep', lambda _: None)
  monkeypatch.setattr(usb.util, 'dispose_resources', lambda _: events.append('release'))
  panel._build_command_packet_header = lambda cmd: bytearray([cmd] + [0] * 15)
  panel._encrypt_command_packet = bytes
  panel._load_protocol_helpers = lambda: None
  panel._connect_device = connect
  panel._clear_endpoint_halt = lambda: None
  panel._drain_input = lambda **kwargs: None
  panel._reset_and_reconnect = lambda: events.append('reset')
  return panel, events, replies


def test_standby_lost_sync_and_stale_replies_do_not_reset_or_publish_live(direct_panel):
  panel, events, replies = direct_panel
  replies.extend([usb.core.USBTimeoutError('idle'), b'', successful_response(14), successful_response(10),
                  successful_response(10), successful_response(14)])
  panel.dim_for_standby()
  panel.close()
  assert not replies
  assert events == [(10, 0, 100), (10, 0, 100), (14, 0, 100), 'release', ('connected', False)]
  assert panel.dev is panel._ep_out is panel._ep_in is None


def test_standby_dims_even_when_all_sync_replies_missing(direct_panel):
  panel, events, replies = direct_panel
  replies.extend([usb.core.USBTimeoutError('idle')] * 3 + [successful_response(14)])
  panel.dim_for_standby()
  assert events == [(10, 0, 100)] * 3 + [(14, 0, 100), 'release']


def test_standby_no_ack_is_bounded_and_closes_without_reset(direct_panel):
  panel, events, replies = direct_panel
  replies.extend([usb.core.USBTimeoutError('idle')] * 6)
  with pytest.raises(TimeoutError):
    panel.dim_for_standby()
  panel.close()
  assert events[:6] == [(10, 0, 100)] * 3 + [(14, 0, 100)] * 3
  assert events[6:] == [('connected', False), (14, 0, 2000), 'release']


def test_live_sync_exhaustion_keeps_one_recovery(direct_panel):
  panel, events, replies = direct_panel
  replies.extend([usb.core.USBTimeoutError('idle')] * 3 + [successful_response(10)])
  panel.open()
  assert events == [(10, 0, 100)] * 3 + ['reset', (10, 0, 100), (14, 0, 2000), ('connected', True)]


def test_live_unplug_does_not_attempt_reset(direct_panel):
  panel, events, replies = direct_panel
  replies.append(usb.core.USBError('No such device'))
  with pytest.raises(RuntimeError, match='disconnected'):
    panel.open()
  assert events == [(10, 0, 100), ('connected', False)]


def test_setup_accepts_only_matching_chunk_response(direct_panel):
  panel, events, replies = direct_panel
  panel._connect_device()
  replies.extend([bytes([17, 1]), successful_response(10), successful_response(17)[:8] + (65536).to_bytes(4, 'big')])
  assert panel._h264_chunk_size(0) == 65536
  assert events == [(17, 0, 100)]


def test_egpu_keeps_original_standby_path(direct_panel, monkeypatch):
  panel, events, _ = direct_panel
  monkeypatch.setattr('cluster_usb_display._usbgpu_reset_protected', lambda: True)
  panel.open = lambda: events.append('original')
  panel.dim_for_standby()
  assert events == ['original']


def recording_display(*, brightness: int = 80, orientation: int = 0):
  display = TuringUsbDisplay(brightness=brightness)
  display.orientation = orientation
  display.dev = object()
  calls = []

  def send(command_id, name, fields=None, **kwargs):
    calls.append((command_id, name, fields, kwargs))
    return successful_response(command_id)

  display._send_command = send
  return display, calls


def test_runtime_brightness_uses_captured_sync_then_command_14(monkeypatch):
  display, calls = recording_display(brightness=65)
  monkeypatch.setattr("cluster_usb_display.time.sleep", lambda _seconds: None)

  assert display.set_brightness(64)
  assert [call[0] for call in calls] == [10, 14]
  assert all(call[3]["expect_response"] is False for call in calls)
  assert calls[1][2] == {8: int(64 / 100 * TURZX_BRIGHTNESS_COMMAND_MAX)}
  assert display.brightness == 64


def streaming_display(monkeypatch, brightness=65):
  display, calls = recording_display(brightness=brightness)
  clock = SimpleNamespace(now=100.0)
  monkeypatch.setattr("cluster_usb_display.time.sleep", lambda _seconds: None)
  monkeypatch.setattr("cluster_usb_display.time.monotonic", lambda: clock.now)
  display._send_h264_chunk_no_ack = lambda chunk, **_kwargs: calls.append((121, chunk))
  display.send_h264_chunk(b"first", wait_for_ack=False)
  return display, calls, clock


def test_brightness_goes_right_after_the_next_frame_of_a_video(monkeypatch):
  display, calls, _ = streaming_display(monkeypatch)

  assert display.set_brightness(64)
  assert display.set_brightness(63)
  assert not display.set_brightness(63)
  assert [call[0] for call in calls] == [121]        # the drawing has not waited for the panel

  display.send_h264_chunk(b"next", wait_for_ack=False)
  display.send_h264_chunk(b"its rest", wait_for_ack=False)
  assert [call[0] for call in calls] == [121, 121, 121]
  display.h264_frame_sent()
  display.send_h264_chunk(b"another", wait_for_ack=False)
  display.h264_frame_sent()
  assert [call[0] for call in calls] == [121, 121, 121, 10, 14, 121]       # once, with the last value
  assert calls[4][2] == {8: int(63 / 100 * TURZX_BRIGHTNESS_COMMAND_MAX)}


def test_brightness_does_not_wait_for_a_video_that_has_ended(monkeypatch):
  display, calls, clock = streaming_display(monkeypatch)

  assert display.set_brightness(0)
  assert [call[0] for call in calls] == [121]
  clock.now += 0.25
  assert not display.set_brightness(0)
  assert [call[0] for call in calls] == [121, 10, 14]
  assert calls[2][2] == {8: 0}


def test_brightness_that_still_waits_does_not_light_a_closed_panel(monkeypatch):
  display, calls, _ = streaming_display(monkeypatch)
  monkeypatch.setattr("cluster_usb_display._set_cluster_hud_connected", lambda _value: None)

  assert display.set_brightness(64)
  display.close()
  assert [call[0] for call in calls] == [121, 14]
  assert calls[1][2] == {8: 0}
  assert not display._brightness_waits


@pytest.mark.parametrize("acked, drain_ms", [(False, 2), (True, 20)])
def test_a_video_whose_answers_count_gets_no_late_one_of_a_setting(monkeypatch, acked, drain_ms):
  display, calls, _ = streaming_display(monkeypatch)
  display._send_h264_chunk_ack = lambda _chunk, **_kwargs: successful_response(121)
  display.send_h264_chunk(b"next", wait_for_ack=acked)
  display.set_brightness(64)
  display.h264_frame_sent()
  assert [call[3]["drain_timeout_ms"] for call in calls if call[0] in (10, 14)] == [drain_ms, drain_ms]


def test_a_setting_fits_between_two_frames(monkeypatch):
  """A panel that has nothing to say lets every read run into its timeout. It was 62 ms, of 33 from frame to frame."""
  clock = SimpleNamespace(now=0.0)
  def wait(seconds):
    clock.now += seconds
  def read(_size, timeout_ms):
    wait(timeout_ms / 1000.0)
    raise usb.core.USBTimeoutError("nothing")
  display = TuringUsbDisplay(brightness=65)
  written = []
  display.dev = object()
  display._ep_in = SimpleNamespace(read=read, bEndpointAddress=0x81)
  display._ep_out = SimpleNamespace(write=lambda packet, _timeout: written.append((packet[0], clock.now)), bEndpointAddress=1)
  display._build_command_packet_header = lambda command: bytearray([command] + [0] * 15)
  display._encrypt_command_packet = bytes
  monkeypatch.setattr("cluster_usb_display.time.sleep", wait)

  assert display.set_brightness(64)
  assert [command for command, _ in written] == [10, 14]
  assert written[1][1] - written[0][1] >= 0.020       # the captured gap stays
  assert clock.now <= 0.026


def test_runtime_orientation_uses_captured_sync_then_command_13(monkeypatch):
  display, calls = recording_display(orientation=0)
  monkeypatch.setattr("cluster_usb_display.time.sleep", lambda _seconds: None)

  assert display.set_orientation(2)
  assert [call[0] for call in calls] == [10, 13]
  assert all(call[3]["expect_response"] is False for call in calls)
  assert calls[1][2] == {8: 2}
  assert display.orientation == 2


def test_runtime_orientation_ignores_unsupported_values():
  display, calls = recording_display(orientation=2)

  assert not display.set_orientation(1)
  assert not display.set_orientation(3, force=True)
  assert calls == []
  assert display.orientation == 2


def test_preopen_orientation_is_carried_by_h264_setup_without_setting_transaction(monkeypatch):
  display = TuringUsbDisplay()
  assert not display.set_orientation(2)
  assert display.orientation == 2

  display.dev = object()
  calls = []
  display._send_optional_command = (
    lambda command_id, name, fields=None, **kwargs:
      calls.append((command_id, name, fields, kwargs))
  )
  display._send_frame_no_ack = (
    lambda command_id, frame, **kwargs:
      calls.append((command_id, "clear-overlay", {8: len(frame)}, kwargs))
  )
  display._h264_chunk_size = lambda _requested: 202752
  monkeypatch.setattr("cluster_usb_display._usbgpu_transfer_active", lambda: False)
  monkeypatch.setattr("cluster_usb_display.time.sleep", lambda _seconds: None)

  assert display.start_h264_stream() == 202752
  assert [call[0] for call in calls] == [10, 111, 112, 13, 14, 52, 102, 15]
  orientation = next(call for call in calls if call[0] == 13)
  assert orientation[2] == {8: 2}
  assert calls[4][2] == {8: int(80 / 100 * TURZX_BRIGHTNESS_COMMAND_MAX)}
  assert all(call[3].get("no_ack_gap_s") == 0.0 for call in calls[:6])
  assert calls[6][3] == {"drain_input": True}
  assert calls[7][3]["no_ack_gap_s"] == 0.0


def test_h264_egpu_coexistence_caps_chunks_and_yields_after_send(monkeypatch):
  assert USBGPU_H264_MAX_CHUNK_SIZE == 32 * 1024
  assert USBGPU_H264_CHUNK_GAP_S == 0.002

  display = TuringUsbDisplay(fast_write=True)
  display.dev = object()
  display._send_optional_command = lambda *_args, **_kwargs: None
  display._send_frame_no_ack = lambda *_args, **_kwargs: None
  display._h264_chunk_size = lambda _requested: 202752
  sent = []
  sleeps = []
  display._send_h264_chunk_no_ack = (
    lambda chunk, *, is_last, drain_input: sent.append((chunk, is_last, drain_input))
  )
  monkeypatch.setattr("cluster_usb_display._usbgpu_transfer_active", lambda: True)
  monkeypatch.setattr("cluster_usb_display.time.sleep", sleeps.append)

  assert display.start_h264_stream() == USBGPU_H264_MAX_CHUNK_SIZE
  assert display._h264_chunk_gap_s == USBGPU_H264_CHUNK_GAP_S

  sleeps.clear()
  display.send_h264_chunk(b"frame", wait_for_ack=False)

  assert sent == [(b"frame", False, False)]
  assert sleeps == [USBGPU_H264_CHUNK_GAP_S]


def test_h264_egpu_coexistence_skips_blocking_chunk_negotiation(monkeypatch):
  display = TuringUsbDisplay()
  display._send_command = lambda *_args, **_kwargs: (_ for _ in ()).throw(
    AssertionError("eGPU mode must not wait for a TURZX response"),
  )
  monkeypatch.setattr("cluster_usb_display._usbgpu_transfer_active", lambda: True)

  assert display._h264_chunk_size(0) > USBGPU_H264_MAX_CHUNK_SIZE


def test_h264_clear_overlay_matches_captured_shape_and_size():
  png = _transparent_h264_overlay_png()

  assert len(png) == 3585
  assert png[:8] == b"\x89PNG\r\n\x1a\n"
  assert int.from_bytes(png[16:20], "big") == 464
  assert int.from_bytes(png[20:24], "big") == 1920


def test_h264_stop_uses_bounded_nonblocking_status_drain():
  display, calls = recording_display()
  display._send_optional_command = (
    lambda command_id, name, fields=None, **kwargs:
      calls.append((command_id, name, fields, kwargs))
  )

  display.stop_h264_stream()

  assert [call[0] for call in calls] == [123, 122, 122]
  assert all(call[3]["no_ack_gap_s"] == 0.080 for call in calls)
  assert all(call[3]["no_ack_drain_attempts"] == 1 for call in calls)


def test_reconnect_does_not_reset_shared_usb_path_while_egpu_is_active(monkeypatch):
  display = TuringUsbDisplay()
  calls = []

  class FakeDevice:
    def reset(self):
      calls.append("reset")

  display.dev = FakeDevice()
  monkeypatch.setattr("cluster_usb_display._usbgpu_reset_protected", lambda: True)
  monkeypatch.setattr(usb.util, "dispose_resources", lambda _dev: calls.append("dispose"))
  monkeypatch.setattr(display, "_connect_device", lambda: calls.append("connect"))
  monkeypatch.setattr("cluster_usb_display.time.sleep", lambda _seconds: None)

  display._reset_and_reconnect()

  assert calls == ["dispose", "connect"]


def test_reconnect_keeps_device_reset_when_egpu_is_not_in_use(monkeypatch):
  display = TuringUsbDisplay()
  calls = []

  class FakeDevice:
    def reset(self):
      calls.append("reset")

  display.dev = FakeDevice()
  monkeypatch.setattr("cluster_usb_display._usbgpu_reset_protected", lambda: False)
  monkeypatch.setattr(usb.util, "dispose_resources", lambda _dev: calls.append("dispose"))
  monkeypatch.setattr(display, "_connect_device", lambda: calls.append("connect"))
  monkeypatch.setattr("cluster_usb_display.time.sleep", lambda _seconds: None)

  display._reset_and_reconnect()

  assert calls == ["reset", "dispose", "connect"]


def test_a_frame_in_several_chunks_is_not_torn_by_a_setting(monkeypatch):
  import queue
  from cluster_h264_pipeline import H264UsbPipeline, _NativeAccessUnit

  sent = []
  pipeline = H264UsbPipeline.__new__(H264UsbPipeline)
  pipeline.usb_display = SimpleNamespace(h264_frame_sent=lambda: sent.append("frame"))
  pipeline.chunk_size, pipeline._packet_queue = 4, queue.Queue()
  pipeline._send_h264_chunk = lambda chunk, _size, source: sent.append(chunk)
  for item in (_NativeAccessUnit((b"1a", b"1b"), False, True), _NativeAccessUnit((b"2",), False, True), None):
    pipeline._packet_queue.put(item)
  pipeline._send_queued_packets()
  assert sent == [b"1a", b"1b", "frame", b"2", "frame"]
