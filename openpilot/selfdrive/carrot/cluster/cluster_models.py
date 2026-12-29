from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Literal

from cluster_config import DEFAULT_LANE_WIDTH_M, WHITE

CruiseDisplayState = Literal["off", "paused", "engaged"]
GitBranchStatusState = Literal["ok", "pull", "missing", "unknown"]


@dataclass(frozen=True, slots=True)
class GitBranchStatus:
    branch: str
    state: GitBranchStatusState
    detail: str = ""


@dataclass(frozen=True, slots=True)
class ModelPathPoint:
    forward_m: float
    lateral_m: float
    lateral_std_m: float | None = None
    speed_mps: float | None = None
    accel_mps2: float | None = None
    orientation_rad: float | None = None
    orientation_rate_rps: float | None = None


def _install_fast_model_path_point_init() -> None:
    """The dataclass's own __init__ sets each frozen slot through object.__setattr__. The HUD makes ~1,500 of these
    points a frame (model lines and their smoothing, the smoothed grid lines), which was ~7% of its frame time on a
    comma 4 (2026-12-21). Setting the same slots through their descriptors makes the same object in half the time.
    Skipped (the dataclass's __init__ stays) if the fields ever differ from the ones written out here."""
    names = ("forward_m", "lateral_m", "lateral_std_m", "speed_mps", "accel_mps2", "orientation_rad",
             "orientation_rate_rps")
    if tuple(f.name for f in fields(ModelPathPoint)) != names or any(
            f.default is not None for f in fields(ModelPathPoint)[2:]):
        return
    s0, s1, s2, s3, s4, s5, s6 = (ModelPathPoint.__dict__[name].__set__ for name in names)

    def __init__(self, forward_m, lateral_m, lateral_std_m=None, speed_mps=None, accel_mps2=None,
                 orientation_rad=None, orientation_rate_rps=None):
        s0(self, forward_m)
        s1(self, lateral_m)
        s2(self, lateral_std_m)
        s3(self, speed_mps)
        s4(self, accel_mps2)
        s5(self, orientation_rad)
        s6(self, orientation_rate_rps)

    __init__.__qualname__ = "ModelPathPoint.__init__"
    ModelPathPoint.__init__ = __init__


_install_fast_model_path_point_init()


@dataclass(frozen=True, slots=True)
class ModelRiskPoint:
    t_s: float
    brake_disengage: float = 0.0
    gas_disengage: float = 0.0
    steer_override: float = 0.0
    hard_brake_3: float = 0.0
    hard_brake_4: float = 0.0
    hard_brake_5: float = 0.0
    gas_press: float = 0.0
    brake_press: float = 0.0


@dataclass(frozen=True, slots=True)
class LaneMarking:
    offset: float
    color: tuple[int, int, int] = WHITE
    style: str = "solid"
    visible: bool = True
    width: int = 5
    model_points: tuple[ModelPathPoint, ...] = ()
    model_lateral_shift_m: float = 0.0


@dataclass(frozen=True, slots=True)
class RouteOverlay:
    video_rgba: bytes | None = None
    video_width: int = 0
    video_height: int = 0
    video_frame_id: str | None = None
    video_status: str | None = None
    camera_stream: str = "road"
    panel_visible: bool = True
    cutin_status: str | None = None
    data_lines: tuple[str, ...] = ()


@dataclass(frozen=True, slots=True)
class LiveDebugInfo:
    live_delay_calibration_percent: float | None = None
    live_delay_lateral_s: float | None = None
    live_torque_calibration_percent: float | None = None
    live_torque_valid: bool | None = None
    live_torque_lat_accel_factor: float | None = None
    live_torque_friction: float | None = None
    live_steer_ratio: float | None = None
    custom_steer_ratio: float | None = None
    steer_actuator_delay_s: float | None = None


@dataclass(frozen=True, slots=True)
class DebugPlotSnapshot:
    mode: int
    title: str
    values: tuple[float, float, float]


@dataclass(frozen=True, slots=True)
class TripReportState:
    duration_s: float = 0.0
    moving_time_s: float = 0.0
    distance_m: float = 0.0
    average_speed_kph: float = 0.0
    max_speed_kph: float = 0.0
    max_accel_mps2: float = 0.0
    max_decel_mps2: float = 0.0
    auto_ratio_percent: float = 0.0
    hard_accel_count: int = 0
    hard_brake_count: int = 0
    hard_corner_count: int = 0


@dataclass(frozen=True, slots=True)
class NaviItemMeta:
    sequence: int
    source_timestamp_ms: int
    received_mono_s: float


@dataclass(frozen=True, slots=True)
class NaviVehicleInfo:
    meta: NaviItemMeta
    latitude: float
    longitude: float
    heading_deg: float
    speed_kph: float
    road_name: str = ""
    virtual_gps: bool = False


@dataclass(frozen=True, slots=True)
class NaviGuidanceInfo:
    meta: NaviItemMeta
    distance_m: int
    time_s: int
    turn_type: int
    road_name: str = ""
    main_text: str = ""
    near_direction: str = ""
    mid_direction: str = ""
    far_direction: str = ""


@dataclass(frozen=True, slots=True)
class NaviLaneInfo:
    meta: NaviItemMeta
    count: int
    distance_m: int
    visible: bool
    lane_play: bool
    current_lane: int
    turn_code: int
    turn_info: tuple[int, ...] = ()
    available: tuple[int, ...] = ()


@dataclass(frozen=True, slots=True)
class NaviSpeedInfo:
    meta: NaviItemMeta
    current_kph: float
    road_limit_kph: int | None = None
    sdi_type: int | None = None
    sdi_distance_m: int | None = None
    sdi_speed_limit_kph: int | None = None
    secondary_sdi_type: int | None = None
    secondary_sdi_distance_m: int | None = None
    secondary_sdi_speed_limit_kph: int | None = None
    section_active: bool = False
    section_speed_limit_kph: int | None = None
    section_average_kph: float | None = None
    section_remaining_distance_m: float | None = None
    section_remaining_time_s: int | None = None
    section_progress: float | None = None


@dataclass(frozen=True, slots=True)
class NaviCrossroadInfo:
    meta: NaviItemMeta
    visible: bool
    distance_m: int
    image_code: int


@dataclass(frozen=True, slots=True)
class NaviRouteInfo:
    meta: NaviItemMeta
    remaining_distance_m: int
    remaining_time_s: int
    moved_distance_m: int
    moved_time_s: int
    total_distance_m: int
    polyline: tuple[tuple[float, float], ...] = ()


@dataclass(frozen=True, slots=True)
class NaviStatusInfo:
    meta: NaviItemMeta
    mode: str
    guidance_active: bool
    off_route: bool
    route_present: bool


@dataclass(frozen=True, slots=True)
class NaviLiveState:
    generation: int
    session_id: str
    vehicle: NaviVehicleInfo | None = None
    current: NaviGuidanceInfo | None = None
    next: NaviGuidanceInfo | None = None
    lane_current: NaviLaneInfo | None = None
    lane_ahead: tuple[NaviLaneInfo, ...] = ()
    speed: NaviSpeedInfo | None = None
    traffic_light: NaviTrafficLightInfo | None = None
    crossroad: NaviCrossroadInfo | None = None
    route: NaviRouteInfo | None = None
    status: NaviStatusInfo | None = None


@dataclass(frozen=True, slots=True)
class NaviDebugInfo:
    title: str
    lines: tuple[str, ...] = ()
    severity: str = "normal"
    speed_limit_kph: int | None = None
    traffic_light: NaviTrafficLightInfo | None = None
    guidance_image: NaviGuidanceImage | None = None


@dataclass(frozen=True, slots=True)
class HudTrafficSignal:
    """One timed lamp from the selected navigation source, using the comma's monotonic clock."""
    lamp: str
    seconds: int                       # 0: not known, only the lamp is
    received_at: float
    distance_m: float | None = None    # of this very light, None: not known
    said_at: float = 0.0               # the same as received_at by the comma's own clock (a Jetson has another one), 0: not known
    counted_at: float | None = None    # since when the seconds go by, if the same ones were told before: None, since received_at

    def fresh(self, now: float) -> bool:
        return 0.0 <= now - self.received_at < 2.5 and self.received_at > 0.0

    def remaining(self, now: float) -> int:
        if not self.fresh(now) or not 1 <= self.seconds <= 999:
            return 0
        return max(0, self.seconds - int(now - (self.received_at if self.counted_at is None else self.counted_at)))


@dataclass(frozen=True, slots=True)
class NaviTrafficLightInfo:
    distance_m: int | None = None
    red_s: int | None = None
    straight_s: int | None = None
    left_s: int | None = None
    right_s: int | None = None
    uturn_s: int | None = None
    red_on: bool | None = None
    straight_on: bool | None = None
    left_on: bool | None = None
    right_on: bool | None = None
    uturn_on: bool | None = None
    meta: NaviItemMeta | None = None


@dataclass(frozen=True, slots=True)
class NaviGuidanceImage:
    image_base64: str = ""
    image_mime: str = ""
    image_hash: str = ""
    width: int = 0
    height: int = 0


@dataclass(frozen=True, slots=True)
class PhoneMediaInfo:
    title: str = ""
    artist: str = ""
    package_name: str = ""
    is_playing: bool = False
    duration_ms: int | None = None
    position_ms: int | None = None
    art_base64: str = ""
    art_mime: str = ""
    art_hash: str = ""
    art_source: str = ""
    art_input_chars: int | None = None
    art_bytes: int | None = None
    art_format: str = ""
    art_status: str = ""
    updated_at_ms: int | None = None
    received_at_ms: int | None = None


@dataclass(frozen=True, slots=True)
class NaviMediaFrame:
    key: str
    sequence: int
    present: bool
    mime: str = ""
    width: int = 0
    height: int = 0
    data: bytes | None = None
    reason: str | None = None
    plane_data: tuple[bytes, bytes, bytes] | None = None
    plane_strides: tuple[int, int, int] | None = None
    hardware_buffer: object | None = None


@dataclass(frozen=True, slots=True)
class NaviItemStatus:
    key: str
    sequence: int
    present: bool
    reason: str | None = None


@dataclass(frozen=True, slots=True)
class NaviDashboardState:
    connected: bool
    endpoint: str
    session_id: str = ""
    app_version: str = ""
    manifest_revision: int = 0
    received_count: int = 0
    last_received_age_ms: int | None = None
    map_frame_age_ms: int | None = None
    map_stream_stalled: bool = False
    peer: str = "-"
    error: str | None = None
    media: tuple[NaviMediaFrame, ...] = ()
    items: tuple[NaviItemStatus, ...] = ()
    app_status: str = ""
    camera_status: str = ""
    composition_status: str = ""


@dataclass(frozen=True, slots=True)
class DetectedVehicle:
    label: str
    longitudinal_m: float
    lateral_m: float
    source: str = "route"
    probability: float = 1.0
    relative_speed_mps: float | None = None
    absolute_speed_kph: float | None = None
    lateral_speed_mps: float | None = None
    acceleration_mps2: float | None = None
    cut_in: bool = False
    primary: bool = False
    ttc_s: float | None = None
    x_std_m: float | None = None
    y_std_m: float | None = None
    radar_track_id: int | None = None


@dataclass(frozen=True, slots=True)
class CameraObject:
    """An object the GM front camera tracks and classifies (cluster_gm_camera.py): forward from the radar like
    radarState dRel, lateral right-positive like RadarPoint; kind is car, truck, moto or ped."""
    object_id: int
    forward_m: float
    lateral_m: float
    width_m: float
    kind: str
    oncoming: bool = False


@dataclass(frozen=True, slots=True)
class RadarPoint:
    label: str
    longitudinal_m: float
    lateral_m: float
    source: str
    relative_speed_mps: float | None = None
    absolute_speed_kph: float | None = None
    lateral_speed_mps: float | None = None
    relative_accel_mps2: float | None = None
    probability: float | None = None
    valid: int | None = None
    valid_count: int | None = None
    in_my_lane: int | None = None
    motion_consistent: bool | None = None
    promotion_held: bool = False


RADAR_ZERO_POSITION_EPS_M = 1e-3
RADAR_MOVING_VEHICLE_MIN_SPEED_KPH = 12.0
RADAR_CROSS_TRAFFIC_MIN_LATERAL_SPEED_MPS = 2.0


def radar_position_is_zero(longitudinal_m: float, lateral_m: float) -> bool:
    return abs(longitudinal_m) <= RADAR_ZERO_POSITION_EPS_M and abs(lateral_m) <= RADAR_ZERO_POSITION_EPS_M


@dataclass(frozen=True, slots=True)
class SimulatorInput:
    throttle: float = 0.0
    brake: float = 0.0
    steering: float = 0.0
    steering_angle_deg: float | None = None
    camera_lane_center_offset_m: float | None = None
    camera_lane_width_m: float = DEFAULT_LANE_WIDTH_M
    surround_yaw_deg: float = 0.0
    surround_pitch_deg: float = 0.0
    surround_view_active: bool = False
    left_signal_requested: bool = False
    right_signal_requested: bool = False


@dataclass(frozen=True, slots=True)
class TpmsInfo:
    fl: float | None = None
    fr: float | None = None
    rl: float | None = None
    rr: float | None = None


@dataclass(frozen=True, slots=True)
class HudRearPark:
    """The rear parking sensors in R: the nearest object's distance and the four zones' levels (1 nearest .. 4, 0 none)
    in the order the car sends them (cluster_reverse.ZONES_LEFT_TO_RIGHT)."""
    distance_m: float | None = None
    zones: tuple[int, int, int, int] = (0, 0, 0, 0)


@dataclass(frozen=True, slots=True)
class HudVehicleInfo:
    """Display-only car readings for HUD layout 2; None means the car does not report it (or not right now)."""
    outside_temp_c: float | None = None
    fuel_percent: float | None = None
    oil_life_percent: float | None = None
    battery_voltage: float | None = None
    coolant_temp_c: float | None = None
    engine_rpm: float | None = None
    intake_temp_c: float | None = None
    generator_load_percent: float | None = None
    diesel: bool = False   # the engine revs lower: its own shift light thresholds


@dataclass(frozen=True, slots=True)
class HudAutoHold:
    """carState.autoHoldSession (Traverse, display-only): a hold at a standstill and its time, or the 4 s after the
    parking brake took it over (epb_transferred, elapsed_s frozen at the hand-off)."""
    elapsed_s: float
    epb_transferred: bool = False


@dataclass(frozen=True, slots=True)
class HudLaunchCar:
    """What of carParams it takes to read a car's pedals and gear (cluster_sport.launch_input)."""
    brand: str = ""
    model: str = ""
    pedal_board: bool = False    # a comma pedal: carState.gas is that board's reading
    single_speed: bool = False   # an electric car has no gear to tell
    flags: int = 0               # the brand's own (HyundaiFlags)


@dataclass(frozen=True, slots=True)
class HudLaunchInput:
    """One carState as layout 3's sport screen times it (cluster_sport.launch_input)."""
    t_s: float             # when the comma stamped it, on the comma's own clock
    speed_mps: float       # the car's, from the slower axle: a spinning one reads fast
    standing: bool
    gas_on: bool
    brake_on: bool
    gas: float | None = None   # how far the driver's foot is down, 0..1; None on a car whose unit is not known
    lateral_g: float | None = None   # + turning right
    gear: int = 0            # 1 to 9, 0 when the car does not tell
    gear_told: int = 0       # and the one its transmission was told to go to
    engaged: bool = False    # selfdriveState.enabled: cruise_display_state is "off" while no speed is set
    cluster_mps: float | None = None   # as the car's cluster reads, what the times go by; None: speed_mps
    spin_mps: float = 0.0    # how far a wheel runs ahead of the others, more than a turn makes it (cluster_sport.wheel_spin)
    car: str = ""            # carParams.carFingerprint: its best times are its own
    speed_sure: bool = True  # not while so many wheels spin that the speed is a guess: then no time is a best one


@dataclass(frozen=True, slots=True)
class HudRouteGuidance:
    """The next maneuver and the trip remainder from carrotMan (phone or Navdy navigation), for HUD layout 2."""
    turn_distance_m: int
    turn_info: int = -1
    main_text: str = ""
    goal_distance_m: int = 0
    goal_time_s: int = 0
    source: str = ""
    turn_type: int = -1  # the TMAP code turn_info is made from (carrotMan nTBTTurnType), -1 unknown
    next_turn_type: int = -1  # the maneuver after it: TMAP code (-1 none)
    next_gap_m: int = 0       # and how far after the coming one it is
    traffic_total_m: int = 0  # the route's traffic bar (carrotMan routeTrafficTotalMeters / Segments): its length
    traffic: tuple[tuple[int, str], ...] = ()  # and its sections: (end m, "G" free / "O" slow / "R" jammed)


@dataclass(frozen=True, slots=True)
class ClusterAlert:
    text1: str
    text2: str = ""
    size: int = 0
    status: int = 0
    alert_type: str = ""


@dataclass(frozen=True, slots=True)
class ClusterUiState:
    speed_kph: float
    accel_mps2: float
    steering: float
    speed_limit_kph: int | None
    speed_limit_source: str | None
    cruise_kph: int | None
    cruise_display_state: CruiseDisplayState
    gear_text: str | None
    cruise_gap: int | None
    lfa_active: bool | None
    left_signal: bool
    right_signal: bool
    left_blindspot: bool
    right_blindspot: bool
    lane_change: str | None
    lane_change_phase: str
    lane_change_progress: float
    highlight_lane: str | None
    highlight_lane_offset: float | None
    ego_lane_offset: float
    road_view_lane_position: float
    camera_lane_center_offset_m: float | None
    lane_width_m: float
    steering_angle_deg: float | None
    surround_yaw_deg: float
    surround_pitch_deg: float
    surround_view_active: bool
    lanes: tuple[LaneMarking, ...]
    onroad: bool = False
    active_lane_line: bool | None = None
    camera_view_mode: int = 0
    extra_left_lane_visible: bool = False
    extra_right_lane_visible: bool = False
    left_road_edge_offset: float | None = None
    right_road_edge_offset: float | None = None
    left_road_edge_points: tuple[ModelPathPoint, ...] = ()
    right_road_edge_points: tuple[ModelPathPoint, ...] = ()
    left_road_edge_lateral_shift_m: float = 0.0
    right_road_edge_lateral_shift_m: float = 0.0
    throttle: float = 0.0
    brake: float = 0.0
    model_path: tuple[ModelPathPoint, ...] = ()
    detected_vehicles: tuple[DetectedVehicle, ...] = ()
    radar_points: tuple[RadarPoint, ...] = ()
    camera_objects: tuple[CameraObject, ...] = ()
    corner_radar_supported: bool = False
    tpms: TpmsInfo = TpmsInfo()
    radar_info_mode: int = 4
    radar_display_mode: int = 0
    radar_source_color_mode: int = 0
    route_overlay: RouteOverlay | None = None
    live_debug: LiveDebugInfo | None = None
    debug_plot: DebugPlotSnapshot | None = None
    trip_report: TripReportState | None = None
    navi_debug: NaviDebugInfo | None = None
    phone_media: PhoneMediaInfo | None = None
    navi_live: NaviLiveState | None = None
    navi_dashboard: NaviDashboardState | None = None
    debug_ui_visible: bool = False
    center_clock_text: str | None = None
    planned_speed_kph: float | None = None
    planned_accel_mps2: float | None = None
    planned_curvature_m_inv: float | None = None
    should_stop: bool = False
    model_confidence: str | None = None
    model_turn_speed_kph: float | None = None
    engaged_prob: float | None = None
    desire_state: tuple[float, ...] = ()
    desire_prediction: tuple[tuple[float, ...], ...] = ()
    risk_points: tuple[ModelRiskPoint, ...] = ()
    brake_disengage_risk: float = 0.0
    gas_disengage_risk: float = 0.0
    steer_override_risk: float = 0.0
    hard_brake_risk: float = 0.0
    gas_press_prob: float = 0.0
    brake_press_prob: float = 0.0
    disengage_risk: float = 0.0
    hard_brake_predicted: bool = False
    lane_change_available_left: bool | None = None
    lane_change_available_right: bool | None = None
    lane_change_prob: float = 0.0
    left_lane_width_m: float | None = None
    right_lane_width_m: float | None = None
    left_road_edge_distance_m: float | None = None
    right_road_edge_distance_m: float | None = None
    left_road_edge_confidence: float = 0.0
    right_road_edge_confidence: float = 0.0
    frame_age: int | None = None
    frame_drop_perc: float | None = None
    model_execution_time_ms: float | None = None
    vision_speed_mps: float | None = None
    vision_yaw_rate_rps: float | None = None
    vision_speed_std_mps: float | None = None
    vision_yaw_rate_std_rps: float | None = None
    camera_device_type: str | None = None
    camera_sensor: str | None = None
    camera_calibration_euler: tuple[float, float, float] | None = None
    wide_camera_from_device_euler: tuple[float, float, float] | None = None
    road_transform_trans: tuple[float, float, float] | None = None
    road_transform_std: tuple[float, float, float] | None = None
    camera_odometry_valid: bool | None = None
    longitudinal_plan_source: str | None = None
    longitudinal_plan_speeds_kph: tuple[float, ...] = ()
    longitudinal_plan_accels_mps2: tuple[float, ...] = ()
    longitudinal_plan_jerks_mps3: tuple[float, ...] = ()
    longitudinal_plan_fcw: bool = False
    longitudinal_plan_should_stop: bool = False
    longitudinal_plan_allow_throttle: bool | None = None
    longitudinal_plan_allow_brake: bool | None = None
    longitudinal_t_follow_s: float | None = None
    longitudinal_desired_distance_m: float | None = None
    longitudinal_v_target_kph: float | None = None
    longitudinal_jerk_target_mps3: float | None = None
    lateral_plan_valid: bool | None = None
    lateral_plan_use_lane_lines: bool | None = None
    lateral_plan_solver_cost: float | None = None
    lateral_plan_debug_text: str | None = None
    lateral_plan_curvatures: tuple[float, ...] = ()
    lateral_plan_curvature_rates: tuple[float, ...] = ()
    display_speed_kph: float | None = None
    traffic_state: int = 0
    driving_mode: int | None = None
    git_status: GitBranchStatus | None = None
    actual_fps: float | None = None
    cluster_core_usage_text: str | None = None
    cpu_usage_percent: float | None = None
    cpu_temp_c: float | None = None
    memory_used_percent: float | None = None
    disk_used_percent: float | None = None
    network_address: str | None = None
    network_connected: bool = False
    egpu_active: bool = False
    external_compute_label: str = ''
    # carrotMan's next speed camera (xSpdLimit / xSpdDist / xSpdType) while one is ahead, for layout 3
    # the safety sign ahead (carrot SDI type, distance, posted limit), display only (layout 3's sign)
    safety_sign_type: int | None = None
    safety_sign_distance_m: int | None = None
    safety_sign_limit_kph: int | None = None
    external_nav_active: bool = False
    vehicle_navi_available: bool = False
    steering_output: float | None = None
    steering_output_normalized: float | None = None
    steering_output_kind: Literal["angle", "torque"] | None = None
    fuel_gauge: float | None = None
    energy_gauge_label: Literal["fuel", "battery"] = "fuel"
    urea_gauge: float | None = None
    ev_mode_valid: bool = False
    ev_mode_active: bool = False
    cruise_override_kph: float | None = None
    cruise_override_label: str | None = None
    cruise_override_color_mode: int = 0
    recorded_cutin_active: bool = False
    recorded_cutin_sound: bool = False
    alert: ClusterAlert | None = None
    vehicle_info: HudVehicleInfo | None = None
    auto_hold: HudAutoHold | None = None   # layout 3's hold pill beside the speed; None when not holding
    route_guidance: HudRouteGuidance | None = None
    # Layout 2's road pill: (label, name) pairs shown in turn, the road the car is on then the destination
    road_labels: tuple[tuple[str, str], ...] = ()
    # The car's own lamps for layout 2/3's ego: the brake lamp as the car lights it (Traverse BCM 0x140; None when the
    # car does not report it) and the hazard switch (left/right_signal stay off during hazards)
    ego_model: str = "generic"
    brake_lights: bool | None = None
    hazard_lights: bool = False
    # The turn lamps the OBD dongle flashes (obd_control's turn-signal hold, not the lever): the side, None when it
    # flashes none, and whether it has them lit this moment. cluster_live also folds the side into left/right_signal.
    # "hazard", both of them: the Carrot-B1 board's hazards while reversing.
    obd_turn: str | None = None
    obd_turn_lit: bool = False
    # layout 3's reversing screen (cluster_reverse), only in R: the sensors when they are on and heard (cluster_rear_park)
    rear_park: HudRearPark | None = None
    door_open: bool = False
    parking_brake: bool = False
    # layout 3's steering wheel: "on" while openpilot steers, engaged or by Always Lateral, "ready" while it could, else "off"
    steer_assist: str = "off"
    launch: HudLaunchInput | None = None   # layout 3's sport screen (cluster_sport); None without the car's data
    # What openpilot's longitudinal control does to the car now, as Navdy shows it (cluster_layout2
    # longitudinal_actuator): "accelerator", "brake" or "coast" with its strength 0..1, "none" while it does not drive
    long_actuator: str = "none"
    long_actuator_level: float = 0.0
    # Tail lamps and beams as the car lights them (Traverse BCM 0x140): None when the car does not report them,
    # else 0 off, 1 tail/parking lamps, 2 low beam, 3 high beam
    exterior_lamps: int | None = None
    # Blind-spot zones beyond lit/dark (GM 0x142): "none", "beside", "approaching", "receding" or "leaving", and the
    # signed closing speed in km/h (+ = coming up from behind), 0 unless approaching or receding
    left_blindspot_state: str = "none"
    right_blindspot_state: str = "none"
    left_blindspot_kph: float = 0.0
    right_blindspot_kph: float = 0.0
    # Current planner cap (km/h) and C4 badge text, only for a confirmed navigation/curve reduction.
    cruise_deceleration: tuple[float, str] | None = None
    nav_signal: HudTrafficSignal | None = None
    road_marks: object | None = None          # what is painted on the road (cluster_roadmarks.RoadMarksInput)
    navi_lanes: object | None = None          # the lanes at the navigation's next lane guidance point (cluster_lanes.NaviLanes)
    road_signal: tuple[int, int] = (0, 0)     # longitudinalPlan.trafficState and signalObservationColor
    road_signal_at: tuple[float, float] | None = None       # when it said so, by this computer's clock and by the comma's own; None: now
    ffsd: object | None = None                # what moves on the road, each with its time (cluster_ffsd_world.Told), in ClusterHudDisplayMode 5
    speed_known: bool = True   # False while the panel at the Jetson has no data from the comma: "--", not a standing car's 0
    ar: object | None = None   # cluster_ar.ArInput, in ClusterHudDisplayMode 4 on a Jetson
    guiding: bool = False      # navigation has a way to go: route_guidance is None for up to 1.3 s in the middle of a turn


@dataclass(frozen=True, slots=True)
class SceneCamera:
    active: bool
    position_x_m: float
    position_y_m: float
    position_z_m: float
    right_x: float
    right_y: float
    right_z: float
    up_x: float
    up_y: float
    up_z: float
    forward_x: float
    forward_y: float
    forward_z: float
    center_y: float
    focal_x: float
    focal_y: float
