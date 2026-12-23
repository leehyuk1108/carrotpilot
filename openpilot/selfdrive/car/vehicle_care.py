"""Receive-only Traverse, Malibu and Elantra readings for display and per-trip fuel reports.

The Malibu decoders and sources sit below the Traverse ones (MALIBU_SOURCES), then the Elantra's (ElantraVehicleCare).

All frames are ones the comma already receives on bus0. Grades come from the Traverse CAN
reverse-engineering record (2026-11-05/06, TRAVERSE_CAN_MAP.md sections 6 and 19-21):

- ECM 0x4D1 byte5: fuel level, raw/255 of a full tank (confirmed: three refuels; 4 -> 100 % took
  79 L of the 82 L AWD tank). byte1 is engine oil temperature, raw - 40 C (likely, not used here).
- ECM 0x3F9 bytes1-2: fuel-used accumulator, big-endian, wraps at 65536 and restarts at 0 when the
  ECM wakes from sleep (likely; about 33.6 uL/count fitted against the fuel level over 1.5 days,
  r=-0.964; warm idle 13 counts/s = 1.57 L/h; zero while the fuel is cut).
- ECM 0x3F9 byte6: engine oil life, raw*100/255 % (confirmed: cluster 25 % = raw 65, reset to 255).
- 0x120 bytes1-3: odometer, 1/64 km (confirmed); byte0 and byte4 are always 0.
- Battery sensor 0x3F3: bytes1-3 low 22 bits current (raw - 0x200000) mA, positive = charging
  (confirmed: cranking -305..-320 A); bytes4-5 terminal voltage in mV (likely: reads about 1.1 V
  above the panda's OBD input). byte0 bits7-6 are 11, except one 00 frame every 64 (a raw sample).
- 0x4EF byte1: battery state of charge, raw*100/255 % (confirmed by coulomb counting against 0x4EB).
"""

FUEL_LEVEL_KEY = "fuel_level"
ENGINE_KEY = "engine"
ODOMETER_KEY = "odometer"
BATTERY_KEY = "battery"
BATTERY_SOC_KEY = "battery_soc"

TANK_LITERS = 82.0  # domestic AWD Traverse
TANK_KEY = "tank_liters"
FUEL_ML_PER_COUNT = 0.0336
FUEL_COUNTER_MODULO = 65536


def decode_fuel_level(data: bytes) -> float | None:
  """Fraction of a full tank, 0..1."""
  if len(data) != 8:
    return None
  return data[5] / 255.0


def decode_engine(data: bytes) -> tuple[int, float] | None:
  """(fuel-used counter, oil life %)."""
  if len(data) != 8:
    return None
  return (data[1] << 8) | data[2], data[6] * 100.0 / 255.0


def decode_odometer(data: bytes) -> float | None:
  if len(data) != 5 or data[0] != 0 or data[4] != 0:
    return None
  raw = (data[1] << 16) | (data[2] << 8) | data[3]
  return raw / 64.0 if raw > 0 else None


def decode_battery(data: bytes) -> tuple[float, float] | None:
  """(terminal voltage V, current A with + charging); None for the raw-sample frame or nonsense."""
  if len(data) != 6 or data[0] & 0xC0 != 0xC0:
    return None
  current_a = ((((data[1] & 0x3F) << 16) | (data[2] << 8) | data[3]) - 0x200000) / 1000.0
  voltage = ((data[4] << 8) | data[5]) / 1000.0
  if not 6.0 <= voltage <= 18.0 or abs(current_a) > 1000.0:
    return None
  return voltage, current_a


def decode_battery_soc(data: bytes) -> float | None:
  if len(data) != 4:
    return None
  return data[1] * 100.0 / 255.0


# Malibu (CHEVROLET_MALIBU_ASCM) readings, from the friend's 179 logged segments (2026-11-16..29,
# MALIBU_CAN_MAP.md 5.5). The car has no battery current sensor (no 0x3F3/0x4EB/0x4EF on any bus).
ENGINE_TEMP_KEY = "engine_temp"
SYSTEM_VOLTAGE_KEY = "system_voltage"
GENERATOR_KEY = "generator"


def decode_engine_temps(data: bytes) -> tuple[float, float] | None:
  """ECM 0x4C1: (coolant C, intake air C). byte2 = DBC EngineCoolantTemp, raw - 40 (a cold start read 35 C and
  warmed to 96..109 C); byte3 = intake air, raw - 40 (near the outside air while driving, 36..41 C at a warm idle).
  Raw 0 (-40 C) is taken as not ready."""
  if len(data) != 8 or not 0 < data[2] <= 180 or not 0 < data[3] <= 180:
    return None
  return data[2] - 40.0, data[3] - 40.0


def decode_system_voltage(data: bytes) -> float | None:
  """BCM 0x12A byte3: system voltage, 0.125 V (11.9..14.5 V logged; GM regulated-voltage steps: ~12.0 V fuel
  economy, 13.5..13.6 V headlamps, 14.0..14.5 V charge mode after a start). About 1.4 V above the comma 3X panda."""
  if len(data) != 8:
    return None
  voltage = data[3] * 0.125
  return voltage if 6.0 <= voltage <= 18.0 else None


def decode_generator_load(data: bytes) -> float | None:
  """ECM 0x3F9 byte7: generator load in % (likely the field duty). 17..100 in 42,220 frames, never above 100;
  larger at low rpm (idle 57, 1,000-2,500 rpm 28-31), with a higher regulated voltage (idle 36 at 12.0 V, 63 at
  13.5 V), headlamps (37 -> 63) and the A/C (19 -> 28); 100 right after a start, then 72..84 within a minute."""
  if len(data) != 8 or data[7] > 100:
    return None
  return float(data[7])


ENGINE_MAX_AGE_NS = 2_000_000_000  # 0x3F9 is 4 Hz; its last value stays valid this long

# (address, bus) -> ((key, decoder, max age ns), ...). Ages allow a few missed frames at each rate.
# The Traverse's ECM sends the same 0x4C1 and 0x3F9 byte7 as the Malibu's (2026-11-30, its logged segments: coolant
# 24 -> 33 C after a cold start and 82 C warm, intake 9..23 C, generator load 21..60 % at idle and 16..17 % driving).
ENGINE_TEMP_SOURCE = (ENGINE_TEMP_KEY, decode_engine_temps, 3_000_000_000)  # 2 Hz
GENERATOR_SOURCE = (GENERATOR_KEY, decode_generator_load, ENGINE_MAX_AGE_NS)  # 4 Hz
TRAVERSE_SOURCES = {
  (0x4D1, 0): ((FUEL_LEVEL_KEY, decode_fuel_level, 3_000_000_000),),  # 2 Hz
  (0x3F9, 0): ((ENGINE_KEY, decode_engine, ENGINE_MAX_AGE_NS), GENERATOR_SOURCE),  # 4 Hz
  (0x120, 0): ((ODOMETER_KEY, decode_odometer, 3_000_000_000),),  # 1 Hz
  (0x3F3, 0): ((BATTERY_KEY, decode_battery, 2_000_000_000),),  # 4 Hz
  (0x4EF, 0): ((BATTERY_SOC_KEY, decode_battery_soc, 3_000_000_000),),  # 1 Hz
  (0x4C1, 0): (ENGINE_TEMP_SOURCE,),
}
MALIBU_SOURCES = {
  (0x4C1, 0): (ENGINE_TEMP_SOURCE,),
  (0x12A, 0): ((SYSTEM_VOLTAGE_KEY, decode_system_voltage, 1_000_000_000),),  # 10 Hz
  (0x3F9, 0): (GENERATOR_SOURCE,),
}


# Hyundai Elantra AD (HYUNDAI_ELANTRA, 2016-2018), all on bus0 and little-endian; from one 1.6 diesel's 24 logged
# segments (2026-12-23/24). Names are hyundai_kia_generic.dbc's except FCO (hyundai_2015_ccan.dbc).
# - EMS20 0x200 bytes0-1 FCO: fuel used in the last 10 ms frame, 0.128 uL (not a running total): 0.67 L/h at a warm
#   idle, 22 km/L at a steady 72 km/h, 0 on overrun. Summed here into the Traverse's counter units.
# - CLU13 0x50C: distance to empty (km) and average economy (0.1 km/L). The fuel level field is always 0 on this car, so
#   the level is DTE / economy over the tank: 40.3 and 31.1 % where the cluster answered 40 and 30.7 % over diagnostics.
# - EMS11 0x316 engine speed, EMS12 0x329 coolant and EMS15 0x547 intake air (both equal to the OBD-II PIDs' values).
# - EngFrzFrm12 0x557: OBD-II PIDs 0B (manifold kPa) and 23 (fuel rail kPa). The fingerprint is the same for the petrol
#   cars, so a diesel is told by its idle: unthrottled (101-111 kPa) at 236-338 bar, where petrol idles near 30 kPa.
FUEL_USED_KEY = "fuel_used"
RPM_KEY = "rpm"
DIESEL_KEY = "diesel"
COOLANT_KEY = "coolant"
INTAKE_KEY = "intake"

ELANTRA_TANK_LITERS = 50.0
ELANTRA_FCO_UL = 0.128
ELANTRA_FCO_MAX_UL = 1000.0     # per 10 ms frame, 360 L/h: more is not fuel (0xFFFF is 8.4 mL)
ELANTRA_ECONOMY_KML = (3.0, 50.0)
DIESEL_IDLE_RPM = (500.0, 1100.0)
DIESEL_IDLE_MIN_MAP_KPA = 85
DIESEL_IDLE_MIN_RAIL_KPA = 18_000
DIESEL_IDLE_FRAMES = 20         # 2 s at 10 Hz


def _bits(data: bytes, start: int, size: int) -> int:
  return (int.from_bytes(data, "little") >> start) & ((1 << size) - 1)


def decode_elantra_fuel_level(data: bytes) -> float | None:
  """Fraction of the tank from the trip computer; None without both values (economy reads 0 after its reset) or in
  other units than km and km/L."""
  if len(data) != 8 or _bits(data, 3, 2) != 0 or _bits(data, 34, 2) != 1:
    return None
  range_km, economy = _bits(data, 24, 10), _bits(data, 6, 10) * 0.1
  if not ELANTRA_ECONOMY_KML[0] <= economy <= ELANTRA_ECONOMY_KML[1]:
    return None
  level = range_km / economy / ELANTRA_TANK_LITERS
  return min(1.0, level) if level <= 1.2 else None


def decode_elantra_rpm(data: bytes) -> float | None:
  raw = _bits(data, 16, 16) if len(data) == 8 else 0xFFFF
  return raw * 0.25 if raw < 0xFF00 else None


def decode_elantra_temp(data: bytes, byte: int) -> float | None:
  """raw * 0.75 - 48 C; 0 and 0xFF are not readings."""
  return data[byte] * 0.75 - 48.0 if len(data) == 8 and 0 < data[byte] < 0xFF else None


def decode_elantra_battery(data: bytes) -> tuple[float, float] | None:
  """BAT11 0x549: (terminal voltage V, current A with + charging)."""
  if len(data) != 8:
    return None
  voltage, current = _bits(data, 24, 14) * 0.001 + 6.0, _bits(data, 0, 16) * 0.01 - 327.0
  return (voltage, current) if 6.0 < voltage <= 18.0 and abs(current) < 320.0 else None


def decode_elantra_battery_soc(data: bytes) -> float | None:
  return float(data[2]) if len(data) == 8 and 0 < data[2] <= 100 else None


class VehicleCare:
  """Latest fresh decoded value per source, from one pass over each CAN batch."""

  def __init__(self, sources: dict):
    self._sources = sources
    self._max_age_ns = {key: age for entries in sources.values() for key, _, age in entries}
    self._longest_age_ns = max(self._max_age_ns.values())
    self._latest: dict[str, tuple[int, object]] = {}

  def update(self, can_packets, now_ns: int) -> dict:
    for sample_ns, frames in can_packets:
      if sample_ns > now_ns or now_ns - sample_ns > self._longest_age_ns:
        continue
      for address, data, bus in frames:
        for key, decode, _ in self._sources.get((address, bus), ()):
          previous = self._latest.get(key)
          if previous is not None and sample_ns < previous[0]:
            continue
          value = decode(data)
          if value is not None:
            self._latest[key] = (sample_ns, value)
    return {key: value for key, (sample_ns, value) in self._latest.items()
            if 0 <= now_ns - sample_ns <= self._max_age_ns[key]}


class TraverseVehicleCare(VehicleCare):
  def __init__(self):
    super().__init__(TRAVERSE_SOURCES)


class MalibuVehicleCare(VehicleCare):
  def __init__(self):
    super().__init__(MALIBU_SOURCES)


ELANTRA_SOURCES = {
  (0x50C, 0): ((FUEL_LEVEL_KEY, decode_elantra_fuel_level, 3_000_000_000),),  # 10 Hz
  (0x316, 0): ((RPM_KEY, decode_elantra_rpm, 500_000_000),),  # 100 Hz
  (0x329, 0): ((COOLANT_KEY, lambda data: decode_elantra_temp(data, 1), 3_000_000_000),),  # 100 Hz
  (0x547, 0): ((INTAKE_KEY, lambda data: decode_elantra_temp(data, 2), 3_000_000_000),),  # 10 Hz
  (0x549, 0): ((BATTERY_KEY, decode_elantra_battery, 2_000_000_000),  # 10 Hz
               (BATTERY_SOC_KEY, decode_elantra_battery_soc, 3_000_000_000)),
}


class ElantraVehicleCare(VehicleCare):
  """The per-frame fuel summed into a counter like the Traverse's, and the diesel told by how it idles."""

  FUEL_ADDRESS, IDLE_ADDRESS = 0x200, 0x557

  def __init__(self):
    super().__init__(ELANTRA_SOURCES)
    self._used_ul = 0.0
    self._fuel_ns = -1
    self._diesel_idle = 0
    self._diesel = False

  def update(self, can_packets, now_ns: int) -> dict:
    values = super().update(can_packets, now_ns)
    rpm = values.get(RPM_KEY)
    for sample_ns, frames in can_packets:
      if sample_ns > now_ns:
        continue
      for address, data, bus in frames:
        if bus != 0:
          continue
        if address == self.FUEL_ADDRESS and len(data) == 6:
          used = _bits(data, 0, 16) * ELANTRA_FCO_UL   # late frames count too: each is its own 10 ms of fuel
          if used <= ELANTRA_FCO_MAX_UL:
            self._used_ul += used
            self._fuel_ns = max(self._fuel_ns, sample_ns)
        elif address == self.IDLE_ADDRESS and len(data) == 8 and not self._diesel:
          idling = rpm is not None and DIESEL_IDLE_RPM[0] <= rpm <= DIESEL_IDLE_RPM[1]
          unthrottled = data[4] >= DIESEL_IDLE_MIN_MAP_KPA and _bits(data, 40, 16) * 10 >= DIESEL_IDLE_MIN_RAIL_KPA
          self._diesel_idle = self._diesel_idle + 1 if idling and unthrottled else 0
          self._diesel = self._diesel_idle >= DIESEL_IDLE_FRAMES
    if self._fuel_ns >= 0 and now_ns - self._fuel_ns <= ENGINE_MAX_AGE_NS:
      values[FUEL_USED_KEY] = int(self._used_ul / (FUEL_ML_PER_COUNT * 1000.0)) % FUEL_COUNTER_MODULO
    coolant, intake = values.pop(COOLANT_KEY, None), values.pop(INTAKE_KEY, None)
    if coolant is not None and intake is not None:
      values[ENGINE_TEMP_KEY] = (coolant, intake)
    values[DIESEL_KEY] = self._diesel
    values[TANK_KEY] = ELANTRA_TANK_LITERS
    return values


def fill_vehicle_care(care, values: dict, can_ok: bool) -> None:
  """Write fresh values into carState.vehicleCare; every group is invalid without good CAN."""
  values = values if can_ok else {}
  fuel = values.get(FUEL_LEVEL_KEY)
  care.fuelLevelValid = fuel is not None
  care.fuelLevel = fuel if fuel is not None else 0.0
  care.fuelTankLiters = float(values.get(TANK_KEY, 0.0))
  engine = values.get(ENGINE_KEY)
  care.engineValid = engine is not None
  care.fuelUsedCounter, care.oilLifePercent = engine if engine is not None else (0, 0.0)
  used = values.get(FUEL_USED_KEY)
  care.fuelUsedValid = used is not None
  if used is not None:
    care.fuelUsedCounter = used
  care.dieselEngine = bool(values.get(DIESEL_KEY, False))
  odometer = values.get(ODOMETER_KEY)
  care.odometerValid = odometer is not None
  care.odometerKm = odometer if odometer is not None else 0.0
  battery = values.get(BATTERY_KEY)
  care.batteryValid = battery is not None
  care.batteryVoltage, care.batteryCurrent = battery if battery is not None else (0.0, 0.0)
  soc = values.get(BATTERY_SOC_KEY)
  care.batterySocValid = soc is not None
  care.batterySocPercent = soc if soc is not None else 0.0
  temps = values.get(ENGINE_TEMP_KEY)
  care.engineTempValid = temps is not None
  care.coolantTempC, care.intakeAirTempC = temps if temps is not None else (0.0, 0.0)
  voltage = values.get(SYSTEM_VOLTAGE_KEY)
  care.systemVoltageValid = voltage is not None
  care.systemVoltage = voltage if voltage is not None else 0.0
  load = values.get(GENERATOR_KEY)
  care.generatorLoadValid = load is not None
  care.generatorLoadPercent = load if load is not None else 0.0


def clear_vehicle_care(care) -> None:
  fill_vehicle_care(care, {}, False)


def vehicle_care_snapshot(car_state) -> dict | None:
  """JSON-ready valid readings from carState (rounded for display), or None when nothing is valid."""
  care = getattr(car_state, "vehicleCare", None)
  if care is None or not bool(getattr(car_state, "canValid", True)) or getattr(car_state, "canTimeout", False):
    return None
  snapshot = {}
  try:
    if care.fuelLevelValid:
      snapshot["fuelLevelPercent"] = round(float(care.fuelLevel) * 100.0, 1)
      snapshot["fuelLiters"] = round(float(care.fuelLevel) * (float(getattr(care, "fuelTankLiters", 0.0)) or TANK_LITERS), 1)
    if care.engineValid:
      snapshot["oilLifePercent"] = round(float(care.oilLifePercent))
    if care.odometerValid:
      snapshot["odometerKm"] = round(float(care.odometerKm), 1)
    if care.batteryValid:
      snapshot["batteryVoltage"] = round(float(care.batteryVoltage), 2)
      snapshot["batteryCurrentA"] = round(float(care.batteryCurrent), 1)
    if care.batterySocValid:
      snapshot["batterySocPercent"] = round(float(care.batterySocPercent))
  except (AttributeError, TypeError, ValueError):
    return None
  return snapshot or None
