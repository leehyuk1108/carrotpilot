from openpilot.system.manager.build import BuildEta, eta_message
from openpilot.system.ui.spinner import ETA_CODEPOINTS, eta_text


def test_eta_waits_for_enough_history():
  eta = BuildEta()
  assert eta.update(10.0, 0.0) is None
  assert eta.update(12.0, 5.0) is None  # under ETA_MIN_SPAN_S


def test_eta_from_steady_rate():
  eta = BuildEta()
  for t in range(0, 31):
    left = eta.update(t * 1.0, float(t))  # 1 % per second
  assert abs(left - 70.0) < 1e-6


def test_eta_follows_the_last_minute_not_the_cached_start():
  eta = BuildEta()
  eta.update(0.0, 0.0)
  eta.update(50.0, 5.0)  # cache hits race through the first half
  for t in range(6, 200):
    left = eta.update(50.0 + (t - 5) * 0.1, float(t))  # then 0.1 % per second
  assert left is not None and 300 < left < 400


def test_eta_messages_and_wording():
  assert eta_message(None) == "eta:?"
  assert eta_message(184.4) == "eta:184"
  assert eta_text("?") == "남은 시간 계산 중"
  assert eta_text("184") == "약 3분 남음"
  assert eta_text("59") == "1분 안에 끝남"
  assert eta_text("184", korean=False) == "About 3 min left"
  for text in (eta_text("?"), eta_text("30"), eta_text("3000")):
    assert all(ord(ch) in ETA_CODEPOINTS for ch in text)
