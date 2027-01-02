from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.ui.can_vnavi import CanVnavi, Guidance


class SM(dict):
  def __init__(self):
    super().__init__(
      carState=NS(canValid=True, canTimeout=False, gearShifter='drive', vehicleNaviCurveRouteActive=True,
                  vehicleNaviCurveRouteState=1, vehicleNaviTurnDistanceUnconfirmed=False, vehicleNaviTurnSource=2,
                  vehicleNaviTurnDisplayType=0, vehicleNaviTurnInfo=1, vehicleNaviTurnDistance=42.,
                  vehicleNaviAdasisForkSide=0, vehicleNaviAdasisForkDistance=0., yawRate=0., vEgo=12.),
      carrotMan=NS(remote='', externalNavigationActive=False, externalNavigationSource='network', xTurnInfo=2),
      carrotNavi=NS(connected=False))
    self.valid = dict.fromkeys(self, True)
    self.alive = self.valid.copy()
    self.recv_frame = dict.fromkeys(self, 15)
    self.recv_time = dict.fromkeys(self, 1.)


@pytest.mark.parametrize('key,value', [
  ('canTimeout', True), ('canValid', False), ('gearShifter', 'reverse'), ('vehicleNaviCurveRouteActive', False),
  ('vehicleNaviCurveRouteState', 0), ('vehicleNaviCurveRouteState', 2), ('vehicleNaviTurnDistanceUnconfirmed', True),
  ('vehicleNaviTurnSource', 0), ('vehicleNaviTurnDisplayType', 10), ('vehicleNaviTurnInfo', -1),
  ('vehicleNaviTurnDistance', -15.), ('vehicleNaviTurnDistance', 0.), ('vehicleNaviTurnDistance', float('nan')),
])
def test_invalid_data_immediately_hides_even_after_valid_turn(key, value):
  sm, nav = SM(), CanVnavi()
  assert nav.update(sm, 10, 1.) == Guidance(1, 42.)
  setattr(sm['carState'], key, value)
  assert nav.update(sm, 10, 1.01) is None


@pytest.mark.parametrize('service', ['carState', 'carrotMan'])
def test_missing_or_old_session(service):
  sm, nav = SM(), CanVnavi()
  sm.recv_time[service] = .4
  assert nav.update(sm, 10, 1.) is None
  sm.recv_time[service] = 1.
  sm.recv_frame[service] = 8
  assert nav.update(sm, 10, 1.) is None


def test_phone_priority_and_immediate_return_to_live_can():
  sm, nav = SM(), CanVnavi()
  cm = sm['carrotMan']
  for source in ('network', 'navdy'):
    cm.externalNavigationSource = source
    cm.externalNavigationActive = True
    assert nav.update(sm, 10, 1.) is None
    cm.externalNavigationActive = False
    assert nav.update(sm, 10, 1.) == Guidance(1, 42.)
  cm.externalNavigationSource = 'network'
  cm.remote = 'phone'
  assert nav.update(sm, 10, 1.) is None
  cm.remote = ''
  sm['carrotNavi'].connected = True
  assert nav.update(sm, 10, 1.) is None
  sm['carrotNavi'].connected = False
  sm['carState'].vehicleNaviTurnInfo = -1
  assert nav.update(sm, 10, 1.) is None
  assert cm.xTurnInfo == 2


@pytest.mark.parametrize('side,sign', [(1, 1), (2, -1)])
def test_only_finish_nearby_turn_with_matching_yaw(side, sign):
  sm, nav = SM(), CanVnavi()
  cs = sm['carState']
  cs.vehicleNaviTurnInfo = side
  for i in range(31):
    now = 1. + i * .1
    sm.recv_time = dict.fromkeys(sm, now)
    cs.yawRate = sign * .4
    cs.vehicleNaviTurnDistance = 55 - i * 1.2
    guide = nav.update(sm, 10, now)
    assert (guide is None) == (cs.vehicleNaviTurnDistance <= 24.)
  cs.yawRate = 0.
  assert nav.update(sm, 10, now) is None
  cs.vehicleNaviTurnDistance = 300.
  assert nav.update(sm, 10, now) == Guidance(side, 300.)


@pytest.mark.parametrize('speed,yaw,source,turn,fork', [
  (0., .6, 2, 1, 0), (8., -.6, 2, 1, 0), (8., 0., 2, 1, 0),
  (8., .6, 1, 1, 0), (8., .6, 2, -1, 1),
])
def test_no_early_exit_at_stop_in_other_direction_for_direct_tbt_or_fork(speed, yaw, source, turn, fork):
  sm, nav = SM(), CanVnavi()
  vars(sm['carState']).update(vEgo=speed, yawRate=yaw, vehicleNaviTurnSource=source, vehicleNaviTurnInfo=turn,
                              vehicleNaviTurnDistance=10., vehicleNaviAdasisForkSide=fork, vehicleNaviAdasisForkDistance=10.)
  for i in range(30):
    now = 1. + i * .1
    sm.recv_time = dict.fromkeys(sm, now)
    assert nav.update(sm, 10, now) == Guidance(3 if fork else turn, 10.)


def test_tollgate_displays_with_or_without_active_route():
  sm, nav = SM(), CanVnavi()
  vars(sm['carState']).update(vehicleNaviTurnSource=1, vehicleNaviTurnInfo=6, vehicleNaviTurnDistance=40.,
                              vehicleNaviCurveRouteActive=False, vehicleNaviCurveRouteState=0)
  assert nav.update(sm, 10, 1.) == Guidance(6, 40.)
  vars(sm['carState']).update(vehicleNaviCurveRouteActive=True, vehicleNaviCurveRouteState=1, vehicleNaviTurnDistance=320.)
  assert nav.update(sm, 10, 1.05) == Guidance(6, 320.)
  sm['carState'].vehicleNaviCurveRouteState = 2
  assert nav.update(sm, 10, 1.1) is None
