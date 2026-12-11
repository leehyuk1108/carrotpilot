"""Traverse hazard switch, BCM 0x140 byte2 bit7 (display only)."""
from openpilot.selfdrive.car.hazard_lights import (HAZARD_ADDRESS, HAZARD_MAX_AGE_NS, TraverseHazardLights, decode_brake_lights,
                                                  decode_exterior_lamps, decode_hazard)

MS = 1_000_000


def frame(hazard, turn=0):
  return bytes([0x00, 0x00, (0x80 if hazard else 0x00) | (turn << 2)])


def test_decode():
  assert decode_hazard(frame(True)) is True
  assert decode_hazard(frame(False)) is False
  assert decode_hazard(frame(False, turn=1)) is False and decode_hazard(frame(False, turn=2)) is False  # a turn signal is not a hazard
  assert decode_hazard(b"\x00\x00") is None


def test_track_and_stale():
  h = TraverseHazardLights()
  assert h.update([], 0) is None
  t = 1000 * MS
  assert h.update([(t, [(HAZARD_ADDRESS, frame(True), 0)])], t) is True
  assert h.update([], t + HAZARD_MAX_AGE_NS) is True               # 1 Hz frame: hold between frames
  assert h.update([], t + HAZARD_MAX_AGE_NS + 1) is None           # gone
  t2 = t + HAZARD_MAX_AGE_NS + 2
  assert h.update([(t2, [(HAZARD_ADDRESS, frame(True), 1), (0x141, frame(True), 0)])], t2) is None  # other bus / address
  assert h.update([(t2, [(HAZARD_ADDRESS, frame(False), 0)])], t2) is False
  assert h.update([(t2 - MS, [(HAZARD_ADDRESS, frame(True), 0)])], t2) is False  # older than the last frame used


def lamp_frame(brake, hazard=False):
  return bytes([0x40 if brake else 0x00, 0x00, 0x80 if hazard else 0x00])


def test_decode_brake_lights():
  assert decode_brake_lights(lamp_frame(True)) is True
  assert decode_brake_lights(lamp_frame(False)) is False
  assert decode_brake_lights(bytes([0xBF, 0xFF, 0xFF])) is False  # every other bit set: only byte0 bit6 is the lamp
  assert decode_brake_lights(b"\x40\x00") is None                 # short frame, like the hazard bit


def test_brake_lights_track_hazard_independently_and_go_stale():
  h = TraverseHazardLights()
  h.update([], 0)
  assert h.brake_lights is None
  t = 1000 * MS
  assert h.update([(t, [(HAZARD_ADDRESS, lamp_frame(True), 0)])], t) is False
  assert h.brake_lights is True
  assert h.update([(t + MS, [(HAZARD_ADDRESS, lamp_frame(False, hazard=True), 0)])], t + MS) is True
  assert h.brake_lights is False
  h.update([], t + MS + HAZARD_MAX_AGE_NS)
  assert h.brake_lights is False                                    # held between 1 Hz frames
  h.update([], t + MS + HAZARD_MAX_AGE_NS + 1)
  assert h.brake_lights is None                                     # stale: unknown, not "off"
  t2 = t + 2 * HAZARD_MAX_AGE_NS
  h.update([(t2, [(HAZARD_ADDRESS, lamp_frame(True), 1)])], t2)
  assert h.brake_lights is None                                     # other bus ignored
  h.update([(t2, [(HAZARD_ADDRESS, b"\x40\x00", 0)])], t2)
  assert h.brake_lights is None                                     # short frame ignored


def test_decode_exterior_lamps():
  assert decode_exterior_lamps(bytes([0x02, 0x00, 0x00])) == (True, False, False)   # bit1 tail/parking lamps
  assert decode_exterior_lamps(bytes([0x12, 0x00, 0x00])) == (True, True, False)    # bit4 low beam
  assert decode_exterior_lamps(bytes([0x92, 0x00, 0x00])) == (True, True, True)     # bit7 high beam
  assert decode_exterior_lamps(bytes([0x6D, 0xFF, 0xFF])) == (False, False, False)  # brake, passing and the rest: no lamp
  assert decode_exterior_lamps(b"\x12\x00") is None


def test_exterior_lamps_track_and_go_stale_with_the_frame():
  h = TraverseHazardLights()
  h.update([], 0)
  assert h.exterior_lamps is None
  t = 1000 * MS
  h.update([(t, [(HAZARD_ADDRESS, bytes([0x52, 0x00, 0x00]), 0)])], t)
  assert h.exterior_lamps == (True, True, False) and h.brake_lights is True
  h.update([], t + HAZARD_MAX_AGE_NS)
  assert h.exterior_lamps == (True, True, False)                    # held between 1 Hz frames
  h.update([], t + HAZARD_MAX_AGE_NS + 1)
  assert h.exterior_lamps is None                                   # stale: unknown, not "off"
