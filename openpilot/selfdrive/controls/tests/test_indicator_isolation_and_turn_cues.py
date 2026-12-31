import math
from types import SimpleNamespace as NS

from blink_observation import LowSpeedOwnership, ObservationSignals
from opendbc.car.hyundai.carstate import CarState, MOTORWAY_CONFIRM_FRAMES
import openpilot.selfdrive.controls.lib.desire_helper as dh_mod
from openpilot.selfdrive.carrot import signal_road_policy as srp
from openpilot.selfdrive.carrot.radar_motion.controller import DPathRadarController


def test_indicator_journal_and_isolation_roundtrip(monkeypatch):
  journal_store = {}

  def fake_read_json(path, default=None):
    if "boundary-indicator.json" in str(path):
      return journal_store.copy() if journal_store else (default if default is not None else {})
    return default if default is not None else {}

  def fake_record(val):
    journal_store.clear()
    journal_store.update(val)

  monkeypatch.setattr(dh_mod, "read_json", fake_read_json)
  dh = dh_mod.DesireHelper(has_rear_bsm=True, boundary_indicator_supported=True)
  now = 1000.0
  low = LowSpeedOwnership()
  meta = NS(indicatorIsolationMask=0, indicatorJournalMonoTime=0)

  assert low.ready(now, now, meta, fake_record) is False
  assert journal_store.get("direction") == 2

  dh._sync_indicator_journal(now + 0.01)
  assert (dh.boundary_indicator.blocked & 2) == 2
  assert math.isclose(dh.indicator_journal_time, now, rel_tol=0.0, abs_tol=1e-6)

  meta.indicatorIsolationMask = dh.boundary_indicator.blocked
  meta.indicatorJournalMonoTime = int(dh.indicator_journal_time * 1e9)
  assert low.ready(now + 0.02, now, meta, fake_record) is True

  obs = ObservationSignals()
  idle_meta = NS(observedIndicator="none", observedIndicatorMonoTime=0, observedIndicatorSource="idle", indicatorIsolationMask=0)
  assert obs.update(now + 0.5, idle_meta, allowed=False, busy=False, record=fake_record) is None
  obs_meta = NS(
    observedIndicator="left",
    observedIndicatorMonoTime=int((now + 1.0) * 1e9),
    observedIndicatorSource="model_desire",
    indicatorIsolationMask=1,
  )
  assert obs.update(now + 1.02, obs_meta, allowed=True, busy=False, record=fake_record) == ("observation", "left")


def test_hyundai_roundabout_tunnel_motorway_and_road_policy():
  cs_dummy = NS(
    ccnc_0x162={"SIGNS": 24},
    ccnc_signs_prev=0,
    roundabout_frames=0,
    roundabout_hold_enabled=True,
    hda_info_4a3={"TunnelExist": 1, "LinkClass": 1},
    tunnel_notice_frames=0,
    tunnel_banned=False,
    tunnel_hold_enabled=True,
    motorway_frames=0,
    hda_info_msg="HDA_INFO_4A3",
    _vehicle_navi_message_timestamp=lambda cp, msg: cp._last_update_nanos,
  )
  ret = NS(vEgo=30 / 3.6, naviRoundabout=False, naviTunnel=False, naviMotorway=False)
  CarState._update_roundabout(cs_dummy, ret)
  assert ret.naviRoundabout is True

  cs_dummy.ccnc_0x162["SIGNS"] = 16
  CarState._update_tunnel(cs_dummy, ret, hda_fresh=True, sign_fresh=True, legacy_hold=False)
  assert ret.naviTunnel is True

  cs_gv80 = NS(ccnc_0x162=None, hda_info_4a3={"TunnelExist": 1}, tunnel_notice_frames=0, tunnel_banned=False, tunnel_hold_enabled=True)
  ret_gv80 = NS(naviTunnel=False)
  CarState._update_tunnel(cs_gv80, ret_gv80, hda_fresh=True, sign_fresh=False, legacy_hold=True)
  assert ret_gv80.naviTunnel is True

  cp = NS(_last_update_nanos=1_000_000_000)
  for _ in range(MOTORWAY_CONFIRM_FRAMES):
    CarState._update_motorway(cs_dummy, cp, ret)
  assert ret.naviMotorway is True

  sm_data = {"carState": NS(canValid=True, naviMotorway=True)}
  sm = NS(
    __getitem__=lambda self, k: sm_data[k],
    seen={"carrotNavi": False, "carState": True},
    valid={"carrotNavi": False, "carState": True},
    alive={"carrotNavi": False, "carState": True},
    recv_time={"carrotNavi": 0.0, "carState": 100.0},
  )
  assert srp.signal_detection_suspended(sm, 100.1, car_state=sm_data["carState"]) is True
  assert srp.signal_detection_suspended(sm, 100.1, car_state=NS(canValid=True, naviMotorway=False)) is False


def test_dpath_radar_controller_closing_merge_field():
  ctrl = DPathRadarController(prefer_corner_radar=True, enable_radar_tracks=1, cut_in_sensitivity=3)
  model_stub = NS(
    position=NS(x=[float(i * 2) for i in range(33)], y=[0.0] * 33),
    orientation=NS(z=[0.0] * 33),
    leadsV3=[],
    meta=NS(laneChangeState="off"),
  )
  out = ctrl.update(time_s=10.0, v_ego=25.0, radar_points=[], model=model_stub, yaw_rate_rad_s=0.0)
  assert out.closing_merge is False
