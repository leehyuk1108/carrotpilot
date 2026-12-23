from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.car.vehicle_care import (
  BATTERY_KEY, BATTERY_SOC_KEY, ENGINE_KEY, ENGINE_TEMP_KEY, FUEL_LEVEL_KEY, GENERATOR_KEY, ODOMETER_KEY,
  DIESEL_KEY, ELANTRA_TANK_LITERS, FUEL_COUNTER_MODULO, FUEL_ML_PER_COUNT, FUEL_USED_KEY, RPM_KEY,
  SYSTEM_VOLTAGE_KEY, ElantraVehicleCare, MalibuVehicleCare, TraverseVehicleCare, clear_vehicle_care, decode_battery, decode_battery_soc,
  decode_engine, decode_engine_temps, decode_fuel_level, decode_generator_load, decode_odometer, decode_system_voltage,
  fill_vehicle_care, vehicle_care_snapshot,
)

# Real frames from the 11/05 drive 000001d4--3 (bus0).
ENGINE = bytes.fromhex("0027b3786900401f")    # counter 10163, oil life raw 64
FUEL = bytes.fromhex("0055000291c90000")      # fuel level raw 201
BATTERY = bytes.fromhex("c0205ee7372c")       # +24.295 A, 14.124 V
SOC = bytes.fromhex("00d0feb3")               # SOC raw 208
ODOMETER = bytes([0x00, 0x3B, 0xE8, 0x80, 0x00])  # 3,926,144 / 64 = 61,346 km


def test_decoders_read_the_documented_fields():
  assert decode_engine(ENGINE) == (10163, pytest.approx(64 * 100 / 255))
  assert decode_fuel_level(FUEL) == pytest.approx(201 / 255)
  voltage, current = decode_battery(BATTERY)
  assert voltage == pytest.approx(14.124) and current == pytest.approx(24.295)
  assert decode_battery_soc(SOC) == pytest.approx(208 * 100 / 255)
  assert decode_odometer(ODOMETER) == pytest.approx(61346.0)


def test_battery_discharge_is_negative_and_raw_sample_frame_is_skipped():
  # -312 A while cranking: raw = 0x200000 - 312000, 10.6 V.
  raw = 0x200000 - 312_000
  frame = bytes([0xC0, (raw >> 16) & 0x3F, (raw >> 8) & 0xFF, raw & 0xFF, 0x29, 0x68])
  voltage, current = decode_battery(frame)
  assert current == pytest.approx(-312.0) and voltage == pytest.approx(10.6)
  assert decode_battery(bytes([0x00]) + BATTERY[1:]) is None  # 1-in-64 raw sample
  assert decode_battery(BATTERY[:4] + bytes([0x00, 0x10])) is None  # 0.016 V is nonsense


@pytest.mark.parametrize("decoder,data", [
  (decode_engine, ENGINE[:7]), (decode_fuel_level, FUEL + b"\x00"), (decode_battery, BATTERY[:5]),
  (decode_battery_soc, SOC[:3]), (decode_odometer, ODOMETER[:4]),
  (decode_odometer, bytes([0x01]) + ODOMETER[1:]), (decode_odometer, bytes(5)),
])
def test_decoders_reject_wrong_shapes(decoder, data):
  assert decoder(data) is None


def test_one_pass_picks_bus0_sources_and_ignores_copies_on_other_buses():
  care = TraverseVehicleCare()
  now = 5_000_000_000
  frames = [(0x3F9, ENGINE, 0), (0x4D1, FUEL, 0), (0x3F3, BATTERY, 0), (0x4EF, SOC, 0), (0x120, ODOMETER, 0),
            (0x3F9, bytes(8), 2), (0x4D1, bytes(8), 2), (0x140, bytes(4), 0)]
  values = care.update([(now, frames)], now)
  assert set(values) == {ENGINE_KEY, GENERATOR_KEY, FUEL_LEVEL_KEY, BATTERY_KEY, BATTERY_SOC_KEY, ODOMETER_KEY}
  assert values[ENGINE_KEY][0] == 10163 and values[GENERATOR_KEY] == 31.0


def test_each_source_expires_on_its_own_age_and_late_frames_do_not_win():
  care = TraverseVehicleCare()
  now = 10_000_000_000
  care.update([(now, [(0x3F9, ENGINE, 0), (0x4D1, FUEL, 0)])], now)
  newer = bytes.fromhex("0029f7746900402b")
  values = care.update([(now + 1, [(0x3F9, newer, 0)]), (now, [(0x3F9, ENGINE, 0)])], now + 1)
  assert values[ENGINE_KEY][0] == 0x29F7
  # 0x3F9 (4 Hz) expires after 2 s, 0x4D1 (2 Hz) after 3 s.
  values = care.update([], now + 2_500_000_000)
  assert ENGINE_KEY not in values and FUEL_LEVEL_KEY in values
  assert care.update([], now + 3_000_000_001) == {}
  # Future frames are ignored.
  assert care.update([(now + 9_000_000_000, [(0x4EF, SOC, 0)])], now + 4_000_000_000) == {}


def builder():
  return NS(fuelLevelValid=None, fuelLevel=None, engineValid=None, fuelUsedCounter=None, oilLifePercent=None,
            odometerValid=None, odometerKm=None, batteryValid=None, batteryVoltage=None, batteryCurrent=None,
            batterySocValid=None, batterySocPercent=None)


def all_values():
  return {FUEL_LEVEL_KEY: 0.5, ENGINE_KEY: (1234, 40.0), ODOMETER_KEY: 61000.5, BATTERY_KEY: (12.6, -1.5),
          BATTERY_SOC_KEY: 82.0}


def test_fill_writes_values_and_invalidates_everything_without_good_can():
  care = builder()
  fill_vehicle_care(care, all_values(), True)
  assert care.fuelLevelValid and care.fuelLevel == 0.5
  assert care.engineValid and care.fuelUsedCounter == 1234 and care.oilLifePercent == 40.0
  assert care.odometerValid and care.odometerKm == 61000.5
  assert care.batteryValid and care.batteryVoltage == 12.6 and care.batteryCurrent == -1.5
  assert care.batterySocValid and care.batterySocPercent == 82.0
  fill_vehicle_care(care, all_values(), False)
  assert not any([care.fuelLevelValid, care.engineValid, care.odometerValid, care.batteryValid, care.batterySocValid])
  assert care.fuelUsedCounter == 0 and care.odometerKm == 0.0
  fill_vehicle_care(care, {ODOMETER_KEY: 1.0}, True)
  assert care.odometerValid and not care.fuelLevelValid
  clear_vehicle_care(care)
  assert not care.odometerValid


def test_snapshot_rounds_valid_values_and_hides_invalid_ones():
  care = builder()
  fill_vehicle_care(care, all_values(), True)
  snapshot = vehicle_care_snapshot(NS(vehicleCare=care, canValid=True, canTimeout=False))
  assert snapshot == {"fuelLevelPercent": 50.0, "fuelLiters": 41.0, "oilLifePercent": 40, "odometerKm": 61000.5,
                      "batteryVoltage": 12.6, "batteryCurrentA": -1.5, "batterySocPercent": 82}
  assert vehicle_care_snapshot(NS(vehicleCare=care, canValid=False, canTimeout=False)) is None
  assert vehicle_care_snapshot(NS(vehicleCare=care, canValid=True, canTimeout=True)) is None
  clear_vehicle_care(care)
  assert vehicle_care_snapshot(NS(vehicleCare=care, canValid=True, canTimeout=False)) is None
  assert vehicle_care_snapshot(NS(canValid=True)) is None


def test_carstate_schema_has_vehicle_care():
  car = pytest.importorskip("openpilot.cereal").car
  cs = car.CarState.new_message()
  cs.canValid = True
  fill_vehicle_care(cs.vehicleCare, all_values(), True)
  with car.CarState.from_bytes(cs.to_bytes()) as restored:
    assert restored.vehicleCare.fuelUsedCounter == 1234
    assert restored.vehicleCare.odometerKm == 61000.5
    assert vehicle_care_snapshot(restored)["batterySocPercent"] == 82


# Real Malibu ASCM frames (bus0): 00000074--980e7ecddc--30 at about 10 s (warm, daytime driving) and
# 0000007f--1dc6d45f62--0 at about 15 s (just after a start, charge mode).
M_TEMPS = bytes.fromhex("10ca893363088000")       # coolant 137-40 = 97 C, intake 51-40 = 11 C
M_VOLTAGE = bytes.fromhex("10f0705f000020a5")     # 95 x 0.125 = 11.875 V
M_ENGINE = bytes.fromhex("00fd063d8726e81c")      # generator load 28 %
M_START_TEMPS = bytes.fromhex("10cb834c59088000")  # 91 C, 36 C at idle
M_START_VOLTAGE = bytes.fromhex("10e0706f000000a5")  # 13.875 V
M_START_ENGINE = bytes.fromhex("00016b8e7b5be563")  # 99 %


def test_malibu_decoders_read_real_frames():
  assert decode_engine_temps(M_TEMPS) == (97.0, 11.0)
  assert decode_engine_temps(M_START_TEMPS) == (91.0, 36.0)
  assert decode_system_voltage(M_VOLTAGE) == pytest.approx(11.875)
  assert decode_system_voltage(M_START_VOLTAGE) == pytest.approx(13.875)
  assert decode_generator_load(M_ENGINE) == 28.0 and decode_generator_load(M_START_ENGINE) == 99.0


@pytest.mark.parametrize("decoder,data", [
  (decode_engine_temps, M_TEMPS[:7]), (decode_engine_temps, M_TEMPS[:2] + bytes([0, 0x33]) + M_TEMPS[4:]),
  (decode_engine_temps, M_TEMPS[:3] + bytes([0]) + M_TEMPS[4:]),
  (decode_system_voltage, M_VOLTAGE[:7]), (decode_system_voltage, M_VOLTAGE[:3] + bytes([0]) + M_VOLTAGE[4:]),
  (decode_generator_load, M_ENGINE[:7]), (decode_generator_load, M_ENGINE[:7] + bytes([101])),
])
def test_malibu_decoders_reject_wrong_shapes_and_not_ready_values(decoder, data):
  assert decoder(data) is None


def test_malibu_and_traverse_each_read_their_own_sources():
  now = 5_000_000_000
  frames = [(0x4C1, M_TEMPS, 0), (0x12A, M_VOLTAGE, 0), (0x3F9, M_ENGINE, 0), (0x3F3, BATTERY, 0), (0x4D1, FUEL, 0),
            (0x4C1, bytes(8), 2), (0x12A, bytes(8), 1)]
  malibu = MalibuVehicleCare().update([(now, frames)], now)
  assert malibu == {ENGINE_TEMP_KEY: (97.0, 11.0), SYSTEM_VOLTAGE_KEY: pytest.approx(11.875), GENERATOR_KEY: 28.0}
  traverse = TraverseVehicleCare().update([(now, frames)], now)
  # the Traverse reads 0x3F9 as its fuel/oil record and its generator load, and 0x4C1 like the Malibu; 0x12A it
  # leaves to its battery sensor (0x3F3)
  assert set(traverse) == {ENGINE_KEY, GENERATOR_KEY, ENGINE_TEMP_KEY, BATTERY_KEY, FUEL_LEVEL_KEY}
  assert traverse[GENERATOR_KEY] == 28.0 and traverse[ENGINE_TEMP_KEY] == (97.0, 11.0)
  # 0x12A (10 Hz) expires after 1 s, 0x4C1 (2 Hz) after 3 s.
  care = MalibuVehicleCare()
  care.update([(now, frames)], now)
  values = care.update([], now + 1_500_000_000)
  assert SYSTEM_VOLTAGE_KEY not in values and ENGINE_TEMP_KEY in values and GENERATOR_KEY in values


def test_fill_writes_malibu_values_and_leaves_the_traverse_ones_invalid():
  care = builder()
  fill_vehicle_care(care, {ENGINE_TEMP_KEY: (95.0, 21.0), SYSTEM_VOLTAGE_KEY: 13.625, GENERATOR_KEY: 63.0}, True)
  assert care.engineTempValid and care.coolantTempC == 95.0 and care.intakeAirTempC == 21.0
  assert care.systemVoltageValid and care.systemVoltage == 13.625
  assert care.generatorLoadValid and care.generatorLoadPercent == 63.0
  assert not any([care.fuelLevelValid, care.engineValid, care.odometerValid, care.batteryValid, care.batterySocValid])
  fill_vehicle_care(care, all_values(), True)
  assert not any([care.engineTempValid, care.systemVoltageValid, care.generatorLoadValid])
  fill_vehicle_care(care, {SYSTEM_VOLTAGE_KEY: 12.0}, False)
  assert not care.systemVoltageValid and care.systemVoltage == 0.0


def test_carstate_schema_has_the_malibu_readings():
  car = pytest.importorskip("openpilot.cereal").car
  cs = car.CarState.new_message()
  fill_vehicle_care(cs.vehicleCare, {ENGINE_TEMP_KEY: (95.0, 21.0), SYSTEM_VOLTAGE_KEY: 13.625, GENERATOR_KEY: 63.0}, True)
  with car.CarState.from_bytes(cs.to_bytes()) as restored:
    care = restored.vehicleCare
    assert care.engineTempValid and care.coolantTempC == 95.0 and care.intakeAirTempC == 21.0
    assert care.systemVoltageValid and care.systemVoltage == 13.625
    assert care.generatorLoadValid and care.generatorLoadPercent == 63.0


def test_traverse_reads_coolant_intake_and_generator_load_from_its_own_frames():
  # Traverse 3e07889d79b48064 segment 0000023b--21 (warm idle): 0x4C1 and 0x3F9 as logged
  now = 5_000_000_000
  values = TraverseVehicleCare().update([(now, [(0x4C1, bytes.fromhex("10ca7a3f5d180000"), 0),
                                                (0x3F9, bytes.fromhex("00552a7e6904da34"), 0)])], now)
  assert values[ENGINE_TEMP_KEY] == (82.0, 23.0)
  assert values[GENERATOR_KEY] == 52.0
  assert values[ENGINE_KEY][1] == pytest.approx(218 * 100.0 / 255.0)


# Real Hyundai Elantra AD 1.6 diesel frames (bus0): 00000094 segment 0, a warm idle in P (2026-12-23).
ELANTRA_IDLE = {0x200: "0e0000000000", 0x316: "4511020d110f0000", 0x329: "4bb5819009200010", 0x50C: "001f00fb04000038",
                0x547: "0000590000000000", 0x549: "5680421020205333", 0x557: "808080806ac70a00"}


def elantra_batches(seconds, start_ns=1_000_000_000, **frames):
  """100 Hz batches: FCO and rpm in each, the 10 Hz frames every tenth."""
  data = {**ELANTRA_IDLE, **{int(k[1:], 16): v for k, v in frames.items()}}
  for i in range(round(seconds * 100)):
    now = start_ns + i * 10_000_000
    yield now, [(now, [(a, bytes.fromhex(d), 0) for a, d in data.items() if d and (a in (0x200, 0x316) or i % 10 == 0)])]


def run_elantra(care, seconds, **kwargs):
  values = {}
  for now, batch in elantra_batches(seconds, **kwargs):
    values = care.update(batch, now)
  return values


def test_elantra_reads_its_logged_idle():
  values = run_elantra(ElantraVehicleCare(), 60.0)
  assert values[RPM_KEY] == 832.5
  assert values[ENGINE_TEMP_KEY] == (87.75, 18.75)
  voltage, current = values[BATTERY_KEY]
  assert voltage == pytest.approx(14.208) and current == pytest.approx(1.54) and values[BATTERY_SOC_KEY] == 66.0
  assert values[FUEL_LEVEL_KEY] == pytest.approx(251 / 12.4 / 50.0)
  # 14 * 0.128 uL each 10 ms: 0.645 L/h
  assert values[FUEL_USED_KEY] * FUEL_ML_PER_COUNT / 1000.0 * 60.0 == pytest.approx(0.645, abs=0.005)


def test_elantra_fuel_sums_every_frame_once_and_goes_stale():
  care, now = ElantraVehicleCare(), 5_000_000_000
  frame = (0x200, bytes.fromhex("e80300000000"), 0)   # 128 uL
  late = [(now - 30_000_000, [frame]), (now - 20_000_000, [frame, (0x200, bytes.fromhex("e80300000000"), 128)]),
          (now, [frame, (0x200, bytes.fromhex("ffff00000000"), 0)])]
  assert care.update(late, now)[FUEL_USED_KEY] == int(3 * 0.128 / FUEL_ML_PER_COUNT)
  assert care.update([], now + 1_000_000_000)[FUEL_USED_KEY] == int(3 * 0.128 / FUEL_ML_PER_COUNT)
  assert FUEL_USED_KEY not in care.update([], now + 3_000_000_000)
  care._used_ul = FUEL_COUNTER_MODULO * FUEL_ML_PER_COUNT * 1000.0 + 100.0
  assert care.update([(now, [frame])], now)[FUEL_USED_KEY] < 10, "it wraps like the Traverse's"


@pytest.mark.parametrize("frame", ["000000fb04000038",   # economy just reset: 0
                                   "080f00fb04000038",   # another economy unit
                                   "001f00fb08000038",   # miles
                                   "001f00ff07000038"])  # 2047 km on this economy: over a full tank
def test_elantra_fuel_level_needs_a_sane_trip_computer(frame):
  assert FUEL_LEVEL_KEY not in run_elantra(ElantraVehicleCare(), 0.5, x50C=frame)


def test_elantra_tells_a_diesel_by_its_idle_and_keeps_it():
  care = ElantraVehicleCare()
  assert run_elantra(care, 1.8)[DIESEL_KEY] is False
  assert run_elantra(care, 0.5, start_ns=2_800_000_000)[DIESEL_KEY] is True
  assert run_elantra(care, 1.0, start_ns=3_300_000_000, x316="0000a01400000000", x557=None)[DIESEL_KEY] is True, "driving on"
  petrol_idle = "8080808020900100"      # 32 kPa, 40 bar
  petrol_open = "8080808064dc0500"      # 100 kPa at 150 bar
  for frame in (petrol_idle, petrol_open):
    assert run_elantra(ElantraVehicleCare(), 5.0, x557=frame)[DIESEL_KEY] is False
  assert run_elantra(ElantraVehicleCare(), 5.0, x316="0000000000000000")[DIESEL_KEY] is False, "engine off"
  assert run_elantra(ElantraVehicleCare(), 5.0, x316="0000983a00000000")[DIESEL_KEY] is False, "not idling (3750 rpm)"


def test_elantra_fills_the_counter_without_an_oil_life():
  car = pytest.importorskip("openpilot.cereal").car
  cs = car.CarState.new_message()
  cs.canValid = True
  values = run_elantra(ElantraVehicleCare(), 3.0)
  fill_vehicle_care(cs.vehicleCare, values, True)
  care = cs.vehicleCare
  assert care.fuelUsedValid and care.fuelUsedCounter == values[FUEL_USED_KEY] > 0
  assert not care.engineValid, "engineValid also promises an oil life, which this car does not send"
  assert care.dieselEngine and care.fuelTankLiters == ELANTRA_TANK_LITERS
  snapshot = vehicle_care_snapshot(cs)
  assert snapshot["fuelLiters"] == pytest.approx(20.2) and "oilLifePercent" not in snapshot
  fill_vehicle_care(care, values, False)
  assert not (care.fuelUsedValid or care.dieselEngine or care.fuelLevelValid) and care.fuelUsedCounter == 0


def test_traverse_fill_is_unchanged_by_the_elantra_fields():
  care = builder()
  fill_vehicle_care(care, all_values(), True)
  assert care.fuelUsedCounter == 1234 and not care.fuelUsedValid and not care.dieselEngine and care.fuelTankLiters == 0.0
