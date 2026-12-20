# 당근웹 "지금 효과 없는 설정" 조사 표 (2026-12-18)

당근웹 설정 화면에서, 지금 이 차와 지금 설정값으로는 바꿔도 아무 효과가 없는 설정을 회색으로 바꾸고 이유를 한 줄 보여 준다.
이 문서는 그 판정 규칙마다 **실제로 그 값을 읽는 코드**와 **무시되는 조건**의 근거 줄을 정리한 것이다.

- 기준 커밋: 원격 `WIP-FR` `85bef88d` 위 `claude/web-inert-settings-1218`. 줄 번호는 이 시점 기준이다.
- 규칙 위치: `openpilot/selfdrive/carrot_settings.json`의 `setting_conditions`(여러 설정이 같이 쓰는 이름 붙은 조건)와 설정별 `inactive_when`.
- 규칙이 걸린 설정 95개, 조건 137개.

## 판정 방식

- **차량 정보:** 서버가 `CarParamsPersistent`(마지막 시동 때 CarParams)에서 읽어 `/api/settings`의 `vehicle`로 보낸다.
  - 항목: `brand`, `car`(지문), `steer_control`(torque/angle), `lateral`(pid/torque/angle), `op_long`, `pcm_cruise`, `radar_unavailable`, `nnff_model`(NNFF 모델 유무), `comma_nn_first`.
  - 코드: `openpilot/selfdrive/carrot/server/services/settings.py`의 `vehicle_facts_from_car_params`, `_nnff_facts`.
- **설정값:** 웹이 지금 저장된 값으로 판정한다. 그래서 NNFF 같은 값을 바꾸면 다시 불러오지 않아도 바로 반영된다.
  - 판정 코드: `openpilot/selfdrive/carrot/web/src/features/settings/inactive.js`.
  - 서버가 판정해서 보내지 않고 웹이 판정하는 이유: 다른 설정을 바꿀 때마다 즉시 다시 판정해야 하기 때문이다. 서버는 규칙과 차량 정보만 보낸다.
- **세 값 판정:** 조건이 확실히 참일 때만 효과 없음이다.
  - 차량 정보가 없으면(시동 전, 차 교체 직후) 차량 조건은 '모름'이다. 모르는 값으로는 회색으로 바꾸지 않는다.
- **NNFF 실제 사용 여부:** Params `NNFF`만으로 정하지 않고 `opendbc_repo/opendbc/car/interfaces.py:372-388`과 같은 순서로 판정한다(아래 `nnff_steering`).
  - `ChevroletSteerFF` 1·2: NNFF 저장값이 0이어도 NNFF를 쓴다.
  - `ChevroletSteerFF` 3: NNFF를 안 쓴다.
  - `ChevroletSteerFF` 0: NNFF 토글, 모델 유무, comma NN 우선 여부로 정한다.
  - 이 선택은 시동 때 CarParams 플래그에 굳는다. 바꾼 값은 다음 시동부터 실제로 적용된다.
- **화면:** 사용자 요청(12/18)에 따라 숨기지 않고 회색 + "효과 없음" + 이유 한 줄로 보여 주며, 값은 바꿀 수 없게 막는다.
  - 처음 계획은 값을 그대로 바꿀 수 있게 두는 것이었지만, 사용자가 "해당 설정이 의미 없으면 그 설정이 비활성화되게", "접어놓을까?"라고 해서 바꿨다.
  - 그룹 목록에서는 카드 맨 아래 "지금 효과 없는 설정 N개"로 접는다.
  - 검색·즐겨찾기·상세 화면에서는 제자리에 회색으로 둔다. 설정 프로필에는 적용하지 않는다.

## 이름 붙은 조건

| 이름 | 판정 |
|---|---|
| `angle_steering` (조향각 제어 차) | 차량.steer_control = angle |
| `chevrolet` (쉐보레(CHEVROLET_*)) | 차량.car가 CHEVROLET_로 시작 |
| `chevrolet_steer_ff_choice` (쉐보레 + ChevroletSteerFF 1·2·3) | 쉐보레(CHEVROLET_*) 그리고 ChevroletSteerFF ∈ {1, 2, 3} |
| `nnff_steering` (NNFF로 조향) | (조향각 제어 차) 아님 그리고 ((쉐보레(CHEVROLET_*) 그리고 ChevroletSteerFF ∈ {1, 2}) 또는 ((쉐보레 + ChevroletSteerFF 1·2·3) 아님 그리고 NNFF = 1 그리고 차량.nnff_model = 참 그리고 차량.comma_nn_first = 거짓)) |
| `pid_steering_fixed` (PID 조향(바꿀 수 없음)) | 차량.lateral = pid 그리고 NNFF = 0 그리고 (쉐보레 + ChevroletSteerFF 1·2·3) 아님 그리고 차량.car ∉ {CHEVROLET_VOLT, CADILLAC_CT6_ACC} |
| `pid_steering` (PID 조향) | PID 조향(바꿀 수 없음) 또는 (차량.lateral = pid 그리고 NNFF = 0 그리고 (쉐보레 + ChevroletSteerFF 1·2·3) 아님 그리고 차량.car ∈ {CHEVROLET_VOLT, CADILLAC_CT6_ACC} 그리고 LateralTorqueCustom = 0) |
| `no_torque_steering` (토크 조향 아님) | 조향각 제어 차 또는 PID 조향 |
| `custom_torque_off` (LateralTorqueCustom 꺼짐) | LateralTorqueCustom ≤ 0 |
| `traverse_op_long` (트래버스 + 오픈파일럿 롱) | 차량.car = CHEVROLET_TRAVERSE 그리고 차량.op_long = 참 |
| `no_op_long` (오픈파일럿 롱 아님) | 차량.op_long = 거짓 |
| `not_hyundai` (현대·기아 아님) | 차량.brand ≠ hyundai |

## 효과 없음으로 표시하는 설정

같은 설정에 조건이 여러 개면 하나라도 참일 때 효과 없음이다. 화면에는 처음으로 참이 된 조건의 이유가 나온다.


#### OBD제어

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `ObdPocketLight`<br>포켓등 늘 켜기 (GM) | 1. ObdControl = 0 | 1. OBD 제어(ObdControl)가 꺼져 있습니다. | `openpilot/selfdrive/carrot/obd_control.py:750`<br>`openpilot/system/manager/process_config.py:181-190` (obd_control은 control_on = ObdControl일 때만 실행) |
| `ObdTurnSignalHold`<br>차로 변경 중 깜빡이 유지 (GM) | 1. ObdControl = 0 | 1. OBD 제어(ObdControl)가 꺼져 있습니다. | `openpilot/selfdrive/carrot/obd_control.py:751`<br>`openpilot/system/manager/process_config.py:181-190` (obd_control은 control_on = ObdControl일 때만 실행) |
| `ObdNightMode`<br>변태모드: 앞 방향지시등 켜 두기 (GM) | 1. ObdControl = 0 | 1. OBD 제어(ObdControl)가 꺼져 있습니다. | `openpilot/selfdrive/carrot/obd_control.py:752`<br>`openpilot/system/manager/process_config.py:181-190` (obd_control은 control_on = ObdControl일 때만 실행) |
| `ObdHighBeamButton`<br>하이빔 버튼 (GM) | 1. ObdControl = 0 | 1. OBD 제어(ObdControl)가 꺼져 있습니다. | `openpilot/selfdrive/carrot/obd_control.py:754`<br>`openpilot/system/manager/process_config.py:181-190` (obd_control은 control_on = ObdControl일 때만 실행) |
| `ObdReverseLamp`<br>리버스 하이빔 | 1. ObdControl = 0 | 1. OBD 제어(ObdControl)가 꺼져 있습니다. | `openpilot/selfdrive/carrot/obd_control.py:755`<br>`openpilot/system/manager/process_config.py:181-190` (obd_control은 control_on = ObdControl일 때만 실행) |
| `ObdReverseButton`<br>리버스 하이빔 버튼 | 1. ObdControl = 0 | 1. OBD 제어(ObdControl)가 꺼져 있습니다. | `openpilot/selfdrive/carrot/obd_control.py:757`<br>`openpilot/system/manager/process_config.py:181-190` (obd_control은 control_on = ObdControl일 때만 실행) |
| `ObdTurnButtons`<br>차로 변경·비상등 버튼 (GM) | 1. ObdControl = 0 | 1. OBD 제어(ObdControl)가 꺼져 있습니다. | `openpilot/selfdrive/carrot/obd_control.py:759`<br>`openpilot/system/manager/process_config.py:181-190`<br>`openpilot/selfdrive/carrot/server/features/obd_turn_buttons.py:70` (웹 버튼도 ObdControl 필요)<br>`openpilot/selfdrive/controls/lib/desire_helper.py:208-212, 593` |
| `ObdLightShow`<br>라이트쇼 (GM) | 1. ObdControl = 0 | 1. OBD 제어(ObdControl)가 꺼져 있습니다. | `openpilot/selfdrive/carrot/obd_control.py:758`<br>`openpilot/system/manager/process_config.py:181-190` (obd_control은 control_on = ObdControl일 때만 실행) |
| `ObdLampTest`<br>등 비트 시험: 하이빔 찾기 (GM) | 1. ObdControl = 0 | 1. OBD 제어(ObdControl)가 꺼져 있습니다. | `openpilot/selfdrive/carrot/obd_control.py:524`<br>`openpilot/system/manager/process_config.py:181-190` (obd_control은 control_on = ObdControl일 때만 실행) |

#### 조향일반

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `GmCurveHold`<br>커브 중 순정 카메라 곡률로 버티기(켜짐, 트래버스) | 1. 차량.car ≠ CHEVROLET_TRAVERSE | 1. 순정 카메라가 차선 곡률을 알려 주는 트래버스에서만 쓰입니다. | `openpilot/selfdrive/controls/controlsd.py:151`<br>`openpilot/selfdrive/car/card.py:208` (순정 카메라 차선 곡률은 트래버스만 만듦) |
| `ClampMinDistLane`<br>클램프 차선 최소거리(135)cm | 1. ClampEnable = 0 | 1. 최소 거리 유지(ClampEnable)가 꺼져 있습니다. | `openpilot/selfdrive/controls/lib/min_distance_clamp.py:80-83`<br>`openpilot/selfdrive/controls/lib/min_distance_clamp.py:274` (enabled 아니면 보정 없음) |
| `ClampMinDistEdge`<br>클램프 도로경계 최소거리(115)cm | 1. ClampEnable = 0 | 1. 최소 거리 유지(ClampEnable)가 꺼져 있습니다. | `openpilot/selfdrive/controls/lib/min_distance_clamp.py:80-83`<br>`openpilot/selfdrive/controls/lib/min_distance_clamp.py:274` |
| `ClampSteerGain`<br>클램프 레인리스 보정 게인x0.1(10) | 1. ClampEnable = 0 | 1. 최소 거리 유지(ClampEnable)가 꺼져 있습니다. | `openpilot/selfdrive/controls/lib/min_distance_clamp.py:83`<br>`openpilot/selfdrive/controls/lib/min_distance_clamp.py:274` |
| `ClampSteerAlert`<br>클램프 보정 알림(켜짐) | 1. ClampEnable = 0<br>2. ClampSteerGain = 0 | 1. 최소 거리 유지(ClampEnable)가 꺼져 있습니다.<br>2. 보정 세기(ClampSteerGain)가 0이라 경고할 보정이 없습니다. | `openpilot/selfdrive/controls/lib/min_distance_clamp.py:80`<br>`openpilot/selfdrive/controls/lib/min_distance_clamp.py:274` (꺼짐·gain ≤ 0이면 보정 0)<br>`openpilot/selfdrive/controls/lib/min_distance_clamp.py:356-366` (경고는 보정 크기로만 켜짐) |

#### 조향토크

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `NNFF`<br>NNFF 토크 제어 | 1. 조향각 제어 차<br>2. 쉐보레 + ChevroletSteerFF 1·2·3 | 1. 이 차는 조향각으로 조향해서 토크 조향 설정을 쓰지 않습니다.<br>2. 쉐보레 조향 앞먹임 선택이 1~3이라 그 선택이 먼저 적용되고, 이 토글은 쓰이지 않습니다. | `opendbc_repo/opendbc/car/interfaces.py:387`<br>`opendbc_repo/opendbc/car/interfaces.py:450` (조향각 차는 NNFF 모델을 안 붙임)<br>`opendbc_repo/opendbc/car/interfaces.py:373-381` (쉐보레 1·2·3 선택이면 토글을 안 봄) |
| `ChevroletSteerFF`<br>쉐보레 조향 앞먹임 선택 | 1. (쉐보레(CHEVROLET_*)) 아님<br>2. 조향각 제어 차 | 1. 쉐보레(CHEVROLET_) 차종에서만 쓰입니다.<br>2. 이 차는 조향각으로 조향해서 토크 조향 설정을 쓰지 않습니다. | `opendbc_repo/opendbc/car/interfaces.py:74-77` (CHEVROLET_가 아니면 0)<br>`opendbc_repo/opendbc/car/interfaces.py:372-381` |
| `LateralTorqueCustom`<br>_LateralTorqueCustom(0) | 1. 조향각 제어 차<br>2. PID 조향(바꿀 수 없음) | 1. 이 차는 조향각으로 조향해서 토크 조향 설정을 쓰지 않습니다.<br>2. 이 차는 PID 조향을 써서 토크 계수를 쓰지 않습니다. | `openpilot/selfdrive/controls/controlsd.py:109-114` (각도→LatControlAngle, pid→LatControlPID, torque일 때만 LatControlTorque)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:398-401`<br>`opendbc_repo/opendbc/car/gm/interface.py:325, 352` (볼트·CT6은 이 값이 켜져야 PID→토크로 바뀜) |
| `LateralTorqueAccelFactor`<br>_LateralTorqueAccelFactor*0.001(2500) | 1. 토크 조향 아님<br>2. LateralTorqueCustom 꺼짐<br>3. NNFF로 조향 | 1. 이 차는 지금 설정으로 토크 조향 제어를 쓰지 않습니다(조향각 또는 PID 조향).<br>2. 토크 계수 직접 입력(LateralTorqueCustom)이 꺼져 있어 이 값은 쓰이지 않습니다.<br>3. NNFF로 조향할 때는 신경망이 조향 힘을 계산해서 이 값은 쓰이지 않습니다. | `openpilot/selfdrive/controls/controlsd.py:109-114` (각도→LatControlAngle, pid→LatControlPID, torque일 때만 LatControlTorque)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:398-409` (LateralTorqueCustom > 0일 때만 읽어 적용)<br>`opendbc_repo/opendbc/car/interfaces.py:372-388` (ChevroletSteerFF 1·2는 NNFF 강제, 3은 NNFF 끔, 0이면 NNFF 토글·모델·comma NN 순서)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:498-562` (NNFF는 torque_from_nn으로 앞먹임 계산)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:585` (모델 출력이 짧은 프레임의 대체 경로에서만 latAccelFactor 사용) |
| `LateralTorqueFriction`<br>_LateralTorqueFriction*0.001(100) | 1. 토크 조향 아님<br>2. LateralTorqueCustom 꺼짐<br>3. 쉐보레(CHEVROLET_*) 그리고 NNFF로 조향 | 1. 이 차는 지금 설정으로 토크 조향 제어를 쓰지 않습니다(조향각 또는 PID 조향).<br>2. 토크 계수 직접 입력(LateralTorqueCustom)이 꺼져 있어 이 값은 쓰이지 않습니다.<br>3. 쉐보레가 NNFF로 달릴 때는 마찰 보정을 쓰지 않아 이 값은 쓰이지 않습니다. | `openpilot/selfdrive/controls/controlsd.py:109-114` (각도→LatControlAngle, pid→LatControlPID, torque일 때만 LatControlTorque)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:398-409` (LateralTorqueCustom > 0일 때만 읽어 적용)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:43` (CHEVROLET_ 전부 FrogPilot 동일 경로)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:564-568` (이 경로는 마찰 보정 안 더함)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:586` (대체 경로도 friction_compensation=False) |
| `LateralTorqueKpV`<br>_LateralTorqueKp*0.01(100) | 1. 토크 조향 아님<br>2. LateralTorqueCustom 꺼짐 | 1. 이 차는 지금 설정으로 토크 조향 제어를 쓰지 않습니다(조향각 또는 PID 조향).<br>2. 토크 계수 직접 입력(LateralTorqueCustom)이 꺼져 있어 이 값은 쓰이지 않습니다. | `openpilot/selfdrive/controls/controlsd.py:109-114` (각도→LatControlAngle, pid→LatControlPID, torque일 때만 LatControlTorque)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:398-409` (LateralTorqueCustom > 0일 때만 읽어 적용) |
| `LateralTorqueKiV`<br>_LateralTorqueKi*0.01(10) | 1. 토크 조향 아님<br>2. LateralTorqueCustom 꺼짐 | 1. 이 차는 지금 설정으로 토크 조향 제어를 쓰지 않습니다(조향각 또는 PID 조향).<br>2. 토크 계수 직접 입력(LateralTorqueCustom)이 꺼져 있어 이 값은 쓰이지 않습니다. | `openpilot/selfdrive/controls/controlsd.py:109-114` (각도→LatControlAngle, pid→LatControlPID, torque일 때만 LatControlTorque)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:398-409` (LateralTorqueCustom > 0일 때만 읽어 적용) |
| `LateralTorqueKf`<br>_LateralTorqueKf*0.01(100) | 1. 토크 조향 아님<br>2. LateralTorqueCustom 꺼짐 | 1. 이 차는 지금 설정으로 토크 조향 제어를 쓰지 않습니다(조향각 또는 PID 조향).<br>2. 토크 계수 직접 입력(LateralTorqueCustom)이 꺼져 있어 이 값은 쓰이지 않습니다. | `openpilot/selfdrive/controls/controlsd.py:109-114` (각도→LatControlAngle, pid→LatControlPID, torque일 때만 LatControlTorque)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:398-409` (LateralTorqueCustom > 0일 때만 읽어 적용) |
| `LateralTorqueKd`<br>_LateralTorqueKd*0.01(0) | 1. 항상 | 1. 토크 조향 제어가 D항에 오차 변화율을 넘기지 않아 이 값은 어떤 차에서도 효과가 없습니다. | `openpilot/selfdrive/controls/lib/latcontrol_torque.py:405-409`<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:592-595` (pid.update에 error_rate를 안 넘김)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:204-208` (d = error_rate × k_d = 0) |
| `LatTorqueLimitPFilter`<br>토크 한도 근처 P 걸러내기(0) | 1. ((쉐보레(CHEVROLET_*) 그리고 NNFF로 조향)) 아님 | 1. 쉐보레가 NNFF로 달릴 때만 쓰입니다. | `openpilot/selfdrive/controls/lib/latcontrol_torque.py:375-378` (FrogPilotWindupPID일 때만)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:267` (그 PID는 nnff_frogpilot_parity일 때만)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:244` (parity = NNFF 사용 + CHEVROLET_) |
| `TraverseCurveSmooth`<br>고속 커브 핸들 출렁임 줄이기(켜짐, 트래버스) | 1. 차량.car ≠ CHEVROLET_TRAVERSE<br>2. (NNFF로 조향) 아님 | 1. 트래버스에서만 쓰입니다.<br>2. 트래버스가 NNFF로 달릴 때만 쓰입니다. 지금 설정으로는 NNFF를 쓰지 않습니다. | `openpilot/selfdrive/controls/lib/latcontrol_torque.py:119-121` (read_switch: 대상 차 아니면 안 읽음)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:248-253` (curve_smooth_car = 트래버스 + NNFF 사용)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:363` |
| `TraverseLowSpeedSmooth`<br>저속 급회전 핸들 출렁임 줄이기(꺼짐, 트래버스) | 1. 차량.car ≠ CHEVROLET_TRAVERSE<br>2. (NNFF로 조향) 아님 | 1. 트래버스에서만 쓰입니다.<br>2. 트래버스가 NNFF로 달릴 때만 쓰입니다. 지금 설정으로는 NNFF를 쓰지 않습니다. | `openpilot/selfdrive/controls/lib/latcontrol_torque.py:119-121`<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:248-253`<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:368` |
| `TurnExitDamp`<br>저속 회전 끝 핸들 넘침 줄이기(꺼짐, GM) | 1. 차량.brand ≠ gm<br>2. 토크 조향 아님 | 1. GM 차에서만 쓰입니다.<br>2. 이 차는 지금 설정으로 토크 조향 제어를 쓰지 않습니다(조향각 또는 PID 조향). | `openpilot/selfdrive/controls/lib/latcontrol_torque.py:179-183` (read_switch: 대상 차 아니면 안 읽음)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:329` (turn_exit_car = CarParams.brand가 gm, NNFF와 무관)<br>`openpilot/selfdrive/controls/lib/latcontrol_torque.py:441`<br>`openpilot/selfdrive/controls/controlsd.py:109-114` (LatControlTorque는 lateralTuning이 torque일 때만, PID 차는 이 코드를 안 탐) |
| `CustomSteerMax`<br>_CustomSteerMax(0) | 1. 차량.brand ∉ {gm, hyundai, toyota, honda}<br>2. 차량.brand = hyundai 그리고 조향각 제어 차 | 1. GM·현대·토요타·혼다 차에서만 쓰입니다.<br>2. 이 차는 조향각으로 조향해서 토크 값을 쓰지 않습니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:478-482`<br>`opendbc_repo/opendbc/car/hyundai/carcontroller.py:263-269`<br>`opendbc_repo/opendbc/car/toyota/carcontroller.py:93`<br>`opendbc_repo/opendbc/car/honda/carcontroller.py:126`<br>`opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py:244-251` (현대 각도 제어는 TORQUE_REQUEST 0)<br>`opendbc_repo/opendbc/car/hyundai/carcontroller.py:461-471` (각도 제어 토크 한도는 lkas_max_torque·steer_handover) |
| `CustomSteerDeltaUp`<br>_CustomSteerDeltaUp(0) | 1. 차량.brand ∉ {gm, hyundai, toyota, honda}<br>2. 차량.brand = hyundai 그리고 조향각 제어 차 | 1. GM·현대·토요타·혼다 차에서만 쓰입니다.<br>2. 이 차는 조향각으로 조향해서 토크 값을 쓰지 않습니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:479-485`<br>`opendbc_repo/opendbc/car/hyundai/carcontroller.py:264-274`<br>`opendbc_repo/opendbc/car/toyota/carcontroller.py:94`<br>`opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py:244-251` |
| `CustomSteerDeltaDown`<br>_CustomSteerDeltaDown(0) | 1. 차량.brand ∉ {gm, hyundai, toyota, honda}<br>2. 차량.brand = hyundai 그리고 조향각 제어 차 | 1. GM·현대·토요타·혼다 차에서만 쓰입니다.<br>2. 이 차는 조향각으로 조향해서 토크 값을 쓰지 않습니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:480-487`<br>`opendbc_repo/opendbc/car/hyundai/carcontroller.py:265`<br>`opendbc_repo/opendbc/car/toyota/carcontroller.py:95`<br>`opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py:244-251` |
| `CustomSteerDeltaUpLC`<br>_CustomSteerDeltaUpLC(0) | 1. 현대·기아 아님<br>2. 조향각 제어 차 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 이 차는 조향각으로 조향해서 토크 값을 쓰지 않습니다. | `opendbc_repo/opendbc/car/hyundai/carcontroller.py:266, 281-284, 306-307`<br>읽는 곳이 현대 코드뿐(위 줄)<br>`opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py:244-251` |
| `CustomSteerDeltaDownLC`<br>_CustomSteerDeltaDownLC(0) | 1. 현대·기아 아님<br>2. 조향각 제어 차 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 이 차는 조향각으로 조향해서 토크 값을 쓰지 않습니다. | `opendbc_repo/opendbc/car/hyundai/carcontroller.py:267, 306-308`<br>읽는 곳이 현대 코드뿐(위 줄)<br>`opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py:244-251` |

#### 크루즈

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `CarrotCruiseDecel`<br>당근크루즈감속도x0.01(-1) | 1. 현대·기아 아님<br>2. 오픈파일럿 롱 아님 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준). | `opendbc_repo/opendbc/car/hyundai/carcontroller.py:860`<br>읽는 곳이 현대 코드뿐(위 줄)<br>`opendbc_repo/opendbc/car/hyundai/carcontroller.py:577-580, 633-635` (오픈파일럿 롱일 때만 호출) |
| `CarrotCruiseAtcDecel`<br>당근크루즈감속도ATCx0.01(-1) | 1. 현대·기아 아님<br>2. 오픈파일럿 롱 아님 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준). | `opendbc_repo/opendbc/car/hyundai/carcontroller.py:861`<br>읽는 곳이 현대 코드뿐(위 줄)<br>`opendbc_repo/opendbc/car/hyundai/carcontroller.py:577-580, 633-635` |

#### 조향튜닝

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `SteerRatioRate`<br>CustomSteerRatioRatex0.01(100) | 1. CustomSR > 10 | 1. 조향비를 직접 정해 두어(CustomSR) 이 배율은 쓰이지 않습니다. | `openpilot/selfdrive/controls/controlsd.py:185-187`<br>`openpilot/selfdrive/controls/lib/steer_ratio.py:13-15` (CustomSR×0.1 > 1이면 그 값을 바로 돌려줌) |

#### 주행튜닝

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `LongTuningKpV`<br>Long KpV(100)x0.01 | 1. 오픈파일럿 롱 아님 | 1. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준). | `openpilot/selfdrive/controls/lib/longcontrol.py:175`<br>`openpilot/selfdrive/controls/controlsd.py:230` (CC.longActive는 CP.openpilotLongitudinalControl일 때만) |
| `LongTuningKf`<br>Long Kf(100)x0.01 | 1. 오픈파일럿 롱 아님 | 1. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준). | `openpilot/selfdrive/controls/lib/longcontrol.py:179`<br>`openpilot/selfdrive/controls/controlsd.py:230` (CC.longActive는 CP.openpilotLongitudinalControl일 때만) |
| `LongTuningKiV`<br>Long KiV(0)x0.01 | 1. 오픈파일럿 롱 아님 | 1. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준). | `openpilot/selfdrive/controls/lib/longcontrol.py:176`<br>`openpilot/selfdrive/controls/controlsd.py:230` (CC.longActive는 CP.openpilotLongitudinalControl일 때만) |

#### 버튼설정

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `NavigationSetSpeed`<br>SET 진입 시 내비 제한속도 적용 | 1. 오픈파일럿 롱 아님<br>2. 차량.pcm_cruise = 참 | 1. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준).<br>2. 이 차는 순정 크루즈가 설정 속도를 정합니다(지난 시동 기준). | `openpilot/selfdrive/car/cruise.py:415-419` (pcmCruise이거나 오픈파일럿 롱 아니면 안 씀) |
| `CruiseButtonTest1`<br>크루즈버튼스팸쏘기(8) | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `opendbc_repo/opendbc/car/hyundai/carcontroller.py:293`<br>읽는 곳이 현대 코드뿐(위 줄) |
| `CruiseButtonTest2`<br>크루즈버튼스팸쉬기(30) | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `opendbc_repo/opendbc/car/hyundai/carcontroller.py:294`<br>읽는 곳이 현대 코드뿐(위 줄) |
| `CruiseButtonTest3`<br>크루즈버튼스팸연속쏘기(1) | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `opendbc_repo/opendbc/car/hyundai/carcontroller.py:295`<br>읽는 곳이 현대 코드뿐(위 줄) |
| `CruiseSpeed1`<br>크루즈속도1(30) | 1. CruiseButtonMode ≠ 3 | 1. 크루즈 버튼 모드(CruiseButtonMode)가 3일 때만 쓰입니다. | `openpilot/selfdrive/car/cruise.py:460, 470`<br>`openpilot/selfdrive/car/cruise.py:1062-1066` (_cruise_speed_table은 CruiseButtonMode 3일 때만 씀) |
| `CruiseSpeed2`<br>크루즈속도2(50) | 1. CruiseButtonMode ≠ 3 | 1. 크루즈 버튼 모드(CruiseButtonMode)가 3일 때만 쓰입니다. | `openpilot/selfdrive/car/cruise.py:461, 470`<br>`openpilot/selfdrive/car/cruise.py:1062-1066` (_cruise_speed_table은 CruiseButtonMode 3일 때만 씀) |
| `CruiseSpeed3`<br>크루즈속도3(80) | 1. CruiseButtonMode ≠ 3 | 1. 크루즈 버튼 모드(CruiseButtonMode)가 3일 때만 쓰입니다. | `openpilot/selfdrive/car/cruise.py:462, 470`<br>`openpilot/selfdrive/car/cruise.py:1062-1066` (_cruise_speed_table은 CruiseButtonMode 3일 때만 씀) |
| `CruiseSpeed4`<br>크루즈속도4(110) | 1. CruiseButtonMode ≠ 3 | 1. 크루즈 버튼 모드(CruiseButtonMode)가 3일 때만 쓰입니다. | `openpilot/selfdrive/car/cruise.py:463, 470`<br>`openpilot/selfdrive/car/cruise.py:1062-1066` (_cruise_speed_table은 CruiseButtonMode 3일 때만 씀) |
| `CruiseSpeed5`<br>크루즈속도5(130) | 1. CruiseButtonMode ≠ 3 | 1. 크루즈 버튼 모드(CruiseButtonMode)가 3일 때만 쓰입니다. | `openpilot/selfdrive/car/cruise.py:464, 470`<br>`openpilot/selfdrive/car/cruise.py:1062-1066` (_cruise_speed_table은 CruiseButtonMode 3일 때만 씀) |
| `PaddleMode`<br>패들시프트모드(0) | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `openpilot/selfdrive/car/cruise.py:452, 1020` (패들 버튼 이벤트일 때만)<br>`opendbc_repo/opendbc/car/hyundai/carstate.py:1613` (패들 버튼 이벤트를 만드는 곳은 현대뿐)<br>`opendbc_repo/opendbc/car/hyundai/carcontroller.py:301` |

#### 주행튜닝

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `CruiseDelay`<br>오토크루즈 재진입 지연시간 x0.01초(12권장) | 1. 항상 | 1. 지금 코드에서 쓰이지 않습니다(GM 자동 크루즈 켜기가 꺼져 있음). | `opendbc_repo/opendbc/car/gm/auto_resume.py:57`<br>`opendbc_repo/opendbc/car/gm/auto_resume.py:60` (auto_cruise_enabled = False 고정)<br>`opendbc_repo/opendbc/car/gm/auto_resume.py:219-227` (그 값이 참일 때만 씀) |
| `ResumeDelay`<br>리쥼재진입 지연시간.x0.01초(6권장) | 1. (트래버스 + 오픈파일럿 롱) 아님<br>2. AutoEngage ≠ 2 | 1. 오픈파일럿이 가감속하는 트래버스에서만 쓰입니다.<br>2. 오토인게이지가 2(자동 재출발)일 때만 쓰입니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:277` (GMAutoResume은 트래버스 롱만)<br>`opendbc_repo/opendbc/car/gm/auto_resume.py:58, 61`<br>`opendbc_repo/opendbc/car/gm/auto_resume.py:103-105, 300` |

#### 가속설정

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `AccelForce`<br>리쥼 가속도: 1346 | 1. (트래버스 + 오픈파일럿 롱) 아님<br>2. AutoEngage ≠ 2 | 1. 오픈파일럿이 가감속하는 트래버스에서만 쓰입니다.<br>2. 오토인게이지가 2(자동 재출발)일 때만 쓰입니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:277`<br>`opendbc_repo/opendbc/car/gm/auto_resume.py:61-62`<br>`opendbc_repo/opendbc/car/gm/auto_resume.py:323-327` (auto_resume_enabled일 때만 가스 펄스) |

#### 오토크루즈

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `AutoCruiseControl`<br>오토크루즈제어(HKG only) | 1. 트래버스 + 오픈파일럿 롱 | 1. 오픈파일럿이 가감속하는 트래버스는 크루즈를 스스로 켜지 않습니다. | `openpilot/selfdrive/car/cruise.py:430-433` (트래버스 롱이면 0으로 덮어씀)<br>`opendbc_repo/opendbc/car/hyundai/carcontroller.py:290` (그 밖에 읽는 곳은 현대) |

#### 시작

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `HDPuse`<br>HDP 사용(CCNC) | 1. 현대·기아 아님<br>2. 오픈파일럿 롱 아님 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준). | `opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py:1025`<br>읽는 곳이 현대 코드뿐(위 줄)<br>`opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py:958` (create_ccnc_messages 안)<br>`opendbc_repo/opendbc/car/hyundai/carcontroller.py:577` |
| `AutoStopOff`<br>오토스톱 자동 끄기(트래버스) | 1. (트래버스 + 오픈파일럿 롱) 아님<br>2. 차량.pcm_cruise = 참 | 1. 오픈파일럿이 가감속하는 트래버스에서만 쓰입니다.<br>2. 이 차는 순정 크루즈가 설정 속도를 정합니다(지난 시동 기준). | `opendbc_repo/opendbc/car/gm/carcontroller.py:307` (트래버스 롱 + pcmCruise 아님일 때만 생성)<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:1002-1003, 1014-1024` |
| `BoltPedalLongMode`<br>볼트 ACC w Pedal 종제어 방식 | 1. 차량.car ≠ CHEVROLET_BOLT_ACC_PEDAL | 1. 볼트 ACC 페달 차(CHEVROLET_BOLT_ACC_PEDAL)에서만 쓰입니다. | `opendbc_repo/opendbc/car/gm/interface.py:191-194` (CHEVROLET_BOLT_ACC_PEDAL + 페달일 때만) |
| `GmClusterTakeSteering`<br>GM 계기판 핸들 경고 (실험) | 1. (트래버스 + 오픈파일럿 롱) 아님 | 1. 오픈파일럿이 가감속하는 트래버스에서만 쓰입니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:249-253` (traverse_sdgm_long = 트래버스 + 오픈파일럿 롱 + 카메라 하네스 + SDGM)<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:264, 488, 997-998` |

#### 감속제어

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `AutoRoadSpeedAdjust`<br>자동도로제한속도감속 (50)% | 1. AutoSpeedUptoRoadSpeedLimit = 0 | 1. 도로 제한속도까지 자동 가속(AutoSpeedUptoRoadSpeedLimit)이 0이라 쓰이지 않습니다. | `openpilot/selfdrive/car/cruise.py:440-441`<br>`openpilot/selfdrive/car/cruise.py:1094-1096` (AutoSpeedUptoRoadSpeedLimit × 제한속도 < 1이면 바로 반환)<br>`openpilot/selfdrive/car/cruise.py:1103-1109` |

#### 화면

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `ShowRouteInfo`<br>경로AR표시(0) | 1. 항상 | 1. 지금 코드에서 이 값을 읽는 곳이 없습니다. | openpilot·opendbc·tools·당근웹 js/src/ui 전체에서 읽는 곳 없음(grep) |

#### 조향일반

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `LaneChangeLeverWait`<br>원터치 차선변경 요청 5회 대기 | 1. 현대·기아 아님 | 1. 현대·기아 CAN-FD 차의 깜빡이 레버 신호로만 동작합니다. | `openpilot/selfdrive/controls/lib/desire_helper.py:152, 563-567`<br>`openpilot/selfdrive/controls/lib/desire_helper.py:181-187` (레버 횟수 신호)<br>`opendbc_repo/opendbc/car/hyundai/carstate.py:867-879` (blinkerLever·StalkCount를 채우는 곳은 현대뿐) |
| `TraversePassNudge`<br>반자동 추월 | 1. 차량.car ≠ CHEVROLET_TRAVERSE<br>2. ObdControl = 0<br>3. ObdTurnSignalHold = 0<br>4. LaneChangeBsmAbort = 0 | 1. 트래버스에서만 쓰입니다.<br>2. OBD 제어(ObdControl)가 꺼져 있습니다.<br>3. OBD 깜빡이 유지(ObdTurnSignalHold)가 꺼져 있습니다.<br>4. BSM 차로 변경 취소(LaneChangeBsmAbort)가 꺼져 있습니다. | `openpilot/selfdrive/controls/lib/desire_lib/pass_nudge.py:20` (트래버스만 생성)<br>`openpilot/selfdrive/controls/lib/desire_lib/pass_nudge.py:150` (ObdControl·ObdTurnSignalHold·LaneChangeBsmAbort 모두 켜져야)<br>`openpilot/selfdrive/carrot/obd_control.py:983` |
| `OnnxBsdEnabled`<br>ONNX 시각 BSD | 1. ShareData = 0 | 1. 데이터 공유(ShareData)가 꺼져 있어 ONNX 분석이 돌지 않습니다. | `openpilot/system/manager/process_config.py:226-228` (xiaoge_data는 ShareData일 때만 실행)<br>`openpilot/selfdrive/carrot/xiaoge_data.py:119` (v_asm_server는 그 안에서만 시작)<br>`openpilot/selfdrive/carrot/xiaoge/v_asm_server.py:241-255` |
| `OnnxLaneThreshold`<br>차선 신뢰도 기준 | 1. ShareData = 0 | 1. 데이터 공유(ShareData)가 꺼져 있어 ONNX 분석이 돌지 않습니다. | `openpilot/system/manager/process_config.py:226-228` (xiaoge_data는 ShareData일 때만 실행)<br>`openpilot/selfdrive/carrot/xiaoge_data.py:119` (v_asm_server는 그 안에서만 시작)<br>`openpilot/selfdrive/carrot/xiaoge/v_asm_server.py:241-255` |
| `OnnxLaneIntervalMs`<br>차선 계산 간격 | 1. ShareData = 0 | 1. 데이터 공유(ShareData)가 꺼져 있어 ONNX 분석이 돌지 않습니다. | `openpilot/system/manager/process_config.py:226-228` (xiaoge_data는 ShareData일 때만 실행)<br>`openpilot/selfdrive/carrot/xiaoge_data.py:119` (v_asm_server는 그 안에서만 시작)<br>`openpilot/selfdrive/carrot/xiaoge/v_asm_server.py:241-255` |
| `OnnxBsdThreshold`<br>BSD 신뢰도 기준 | 1. ShareData = 0<br>2. OnnxBsdEnabled = 0 | 1. 데이터 공유(ShareData)가 꺼져 있어 ONNX 분석이 돌지 않습니다.<br>2. ONNX 사각지대 감지(OnnxBsdEnabled)가 꺼져 있습니다. | `openpilot/system/manager/process_config.py:226-228`<br>`openpilot/selfdrive/carrot/xiaoge/v_asm_server.py:251-253`<br>`openpilot/selfdrive/carrot/xiaoge/v_asm_server.py:550, 565` (사각지대 감지 꺼지면 추론 건너뜀) |
| `OnnxBsdSmoothingMs`<br>BSD 유지 시간 | 1. ShareData = 0<br>2. OnnxBsdEnabled = 0 | 1. 데이터 공유(ShareData)가 꺼져 있어 ONNX 분석이 돌지 않습니다.<br>2. ONNX 사각지대 감지(OnnxBsdEnabled)가 꺼져 있습니다. | `openpilot/system/manager/process_config.py:226-228`<br>`openpilot/selfdrive/carrot/xiaoge/v_asm_server.py:251-253`<br>`openpilot/selfdrive/carrot/xiaoge/v_asm_server.py:550, 565` (사각지대 감지 꺼지면 추론 건너뜀) |
| `OnnxBsdIntervalMs`<br>BSD 계산 간격 | 1. ShareData = 0<br>2. OnnxBsdEnabled = 0 | 1. 데이터 공유(ShareData)가 꺼져 있어 ONNX 분석이 돌지 않습니다.<br>2. ONNX 사각지대 감지(OnnxBsdEnabled)가 꺼져 있습니다. | `openpilot/system/manager/process_config.py:226-228`<br>`openpilot/selfdrive/carrot/xiaoge/v_asm_server.py:251-253`<br>`openpilot/selfdrive/carrot/xiaoge/v_asm_server.py:550, 565` (사각지대 감지 꺼지면 추론 건너뜀) |

#### 시작

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `HapticFeedbackWhenSpeedCamera`<br>핸들햅틱기능사용(0) | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `opendbc_repo/opendbc/car/hyundai/carcontroller.py:291`<br>읽는 곳이 현대 코드뿐(위 줄) |
| `MaxAngleFrames`<br>MaxAngleFrames(89) | 1. 현대·기아 아님<br>2. 조향각 제어 차 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 이 차는 조향각으로 조향해서 토크 값을 쓰지 않습니다. | `opendbc_repo/opendbc/car/hyundai/carcontroller.py:262, 319-321`<br>읽는 곳이 현대 코드뿐(위 줄)<br>`opendbc_repo/opendbc/car/hyundai/carcontroller.py:340-341` (각도 제어면 apply_steer_req를 latActive로 덮어씀) |
| `IsLdwsCar`<br>HYUNDAI: LDWS ONLY CAR(0) | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `opendbc_repo/opendbc/car/hyundai/carcontroller.py:240`<br>읽는 곳이 현대 코드뿐(위 줄) |
| `CanfdHDA2`<br>CANFD HDA2지원(0) | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `opendbc_repo/opendbc/car/hyundai/interface.py:47`<br>읽는 곳이 현대 코드뿐(위 줄) |
| `HyundaiCanfdClusterDirectTx`<br>계기판 CAN 직접 송신 | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `opendbc_repo/opendbc/car/hyundai/interface.py:156`<br>읽는 곳이 현대 코드뿐(위 줄) |
| `CanfdDebug`<br>CANFD Debug(0) | 1. 현대·기아 아님<br>2. 오픈파일럿 롱 아님 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준). | `opendbc_repo/opendbc/car/hyundai/carcontroller.py:298, 586`<br>읽는 곳이 현대 코드뿐(위 줄)<br>`opendbc_repo/opendbc/car/hyundai/carcontroller.py:577` (create_ccnc_messages는 오픈파일럿 롱일 때만) |

#### 레이더설정

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `EnableRadarTracks`<br>레이더트랙,SCC레이더설정(0) | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `openpilot/selfdrive/carrot/radar/__init__.py:9-12` (현대가 아니면 설정값 무시하고 자동)<br>`openpilot/selfdrive/controls/plannerd.py:41-46`<br>`openpilot/selfdrive/carrot/radar/radard_dpath.py:66-79` |
| `EnableCornerRadar`<br>코너레이더 사용(0) | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `openpilot/selfdrive/carrot/radar/radard_dpath.py:58-62` (brand == hyundai)<br>`openpilot/selfdrive/monitoring/dm2d.py:35`<br>`opendbc_repo/opendbc/car/hyundai/carstate.py:1484` |

#### 차량간격

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `CruiseGapLevels`<br>갭 단계 수 | 1. 오픈파일럿 롱 아님 | 1. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준). | `openpilot/selfdrive/car/cruise.py:960-963` (오픈파일럿 롱이 아니면 gap_levels를 최대값으로 덮어씀) |
| `Lead2Predecel`<br>앞의 앞차 감속 미리 대비(0) | 1. 오픈파일럿 롱 아님<br>2. 차량.radar_unavailable = 참 | 1. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준).<br>2. 이 차는 레이더를 쓰지 않습니다(지난 시동 기준). | `openpilot/selfdrive/controls/lib/lead2_predecel.py:383-392` (GM + 오픈파일럿 롱 + 레이더 있음)<br>`openpilot/selfdrive/controls/lib/longitudinal_planner.py:119` |
| `CutInEarlyBrake`<br>가까운 끼어들기 미리 감속(0) | 1. 오픈파일럿 롱 아님<br>2. 차량.radar_unavailable = 참 | 1. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준).<br>2. 이 차는 레이더를 쓰지 않습니다(지난 시동 기준). | `openpilot/selfdrive/controls/lib/longitudinal_planner.py:124-130` (Lead2Predecel과 같은 판정)<br>`openpilot/selfdrive/controls/lib/longitudinal_planner.py:175` |

#### 주행튜닝

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `StoppingAccel`<br>정지시작가속도x0.01(-50) | 1. 오픈파일럿 롱 아님 | 1. 이 차는 오픈파일럿이 가감속을 맡지 않습니다(지난 시동 기준). | `openpilot/selfdrive/controls/lib/longcontrol.py:152`<br>`openpilot/selfdrive/controls/controlsd.py:230` (CC.longActive는 CP.openpilotLongitudinalControl일 때만) |
| `StopBrakeEase`<br>정차 직전 브레이크 풀기 %(30) | 1. 오픈파일럿 롱 아님 또는 차량.car ∉ {BUICK_BABYENCLAVE, CADILLAC_XT4, CHEVROLET_EQUINOX, CHEVROLET_MALIBU, CHEVROLET_MALIBU_ASCM, CHEVROLET_SILVERADO, CHEVROLET_TRAILBLAZER, CHEVROLET_TRAVERSE, CHEVROLET_TRAX} | 1. 오픈파일럿이 가감속하는 GM 엔진차(실버라도·이쿼녹스·트레일블레이저·트랙스·XT4·트래버스·엔클레이브·말리부)에서만 쓰입니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:213-215` (smooth_stop = 오픈파일럿 롱 + CAMERA_ACC·SDGM·MALIBU_CLUSTER 중 EV·CC 전용 아님; 계산하면 9개 차)<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:497-511`<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:383` |
| `StopBrakeEaseSpeed`<br>브레이크 풀기 시작 속도 km/h(4) | 1. 오픈파일럿 롱 아님 또는 차량.car ∉ {BUICK_BABYENCLAVE, CADILLAC_XT4, CHEVROLET_EQUINOX, CHEVROLET_MALIBU, CHEVROLET_MALIBU_ASCM, CHEVROLET_SILVERADO, CHEVROLET_TRAILBLAZER, CHEVROLET_TRAVERSE, CHEVROLET_TRAX}<br>2. StopBrakeEase = 0 | 1. 오픈파일럿이 가감속하는 GM 엔진차(실버라도·이쿼녹스·트레일블레이저·트랙스·XT4·트래버스·엔클레이브·말리부)에서만 쓰입니다.<br>2. 정차 브레이크 완화(StopBrakeEase)가 0이라 쓰이지 않습니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:213-215` (smooth_stop = 오픈파일럿 롱 + CAMERA_ACC·SDGM·MALIBU_CLUSTER 중 EV·CC 전용 아님; 계산하면 9개 차)<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:497-511`<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:383, 396` (stop_ease_pct ≤ 0이면 안 씀) |
| `StopBrakeSettleTime`<br>정차 후 풀린 브레이크 유지 시간(48)x0.01초 | 1. 오픈파일럿 롱 아님 또는 차량.car ∉ {BUICK_BABYENCLAVE, CADILLAC_XT4, CHEVROLET_EQUINOX, CHEVROLET_MALIBU, CHEVROLET_MALIBU_ASCM, CHEVROLET_SILVERADO, CHEVROLET_TRAILBLAZER, CHEVROLET_TRAVERSE, CHEVROLET_TRAX}<br>2. StopBrakeEase = 0 | 1. 오픈파일럿이 가감속하는 GM 엔진차(실버라도·이쿼녹스·트레일블레이저·트랙스·XT4·트래버스·엔클레이브·말리부)에서만 쓰입니다.<br>2. 정차 브레이크 완화(StopBrakeEase)가 0이라 쓰이지 않습니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:213-215` (smooth_stop = 오픈파일럿 롱 + CAMERA_ACC·SDGM·MALIBU_CLUSTER 중 EV·CC 전용 아님; 계산하면 9개 차)<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:497-511`<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:442-445, 695` (stop_ease_pct > 0일 때만) |
| `StopCreepBrake`<br>저속 크립 보상 브레이크 %(100) | 1. 오픈파일럿 롱 아님 또는 차량.car ∉ {BUICK_BABYENCLAVE, CADILLAC_XT4, CHEVROLET_EQUINOX, CHEVROLET_MALIBU, CHEVROLET_MALIBU_ASCM, CHEVROLET_SILVERADO, CHEVROLET_TRAILBLAZER, CHEVROLET_TRAVERSE, CHEVROLET_TRAX} | 1. 오픈파일럿이 가감속하는 GM 엔진차(실버라도·이쿼녹스·트레일블레이저·트랙스·XT4·트래버스·엔클레이브·말리부)에서만 쓰입니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:213-215` (smooth_stop = 오픈파일럿 롱 + CAMERA_ACC·SDGM·MALIBU_CLUSTER 중 EV·CC 전용 아님; 계산하면 9개 차)<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:497-511`<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:405` |
| `TraverseCoastBrake`<br>약한 감속에 마찰 브레이크 안 쓰기 (트래버스) | 1. (트래버스 + 오픈파일럿 롱) 아님 | 1. 오픈파일럿이 가감속하는 트래버스에서만 쓰입니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:249-253` (traverse_sdgm_long = 트래버스 + 오픈파일럿 롱 + 카메라 하네스 + SDGM)<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:267, 489-491` |
| `BoltLowSpeedBrake`<br>볼트 저속 브레이크 일찍 걸기(2) | 1. 오픈파일럿 롱 아님 또는 차량.car ∉ {CHEVROLET_BOLT_EUV, CHEVROLET_BOLT_ACC_PEDAL} | 1. 카메라 종제어로 달리는 볼트 EUV에서만 쓰입니다. | `opendbc_repo/opendbc/car/gm/values.py:451-458` (is_bolt_camera_long)<br>`opendbc_repo/opendbc/car/gm/carcontroller.py:287, 492-493`<br>`openpilot/selfdrive/controls/lib/longitudinal_planner.py:421` |
| `TraversePedalTap`<br>페달로 정지 대기 풀기 세기 (트래버스) | 1. (트래버스 + 오픈파일럿 롱) 아님 | 1. 오픈파일럿이 가감속하는 트래버스에서만 쓰입니다. | `opendbc_repo/opendbc/car/gm/carcontroller.py:279, 494-496`<br>`opendbc_repo/opendbc/car/gm/traverse_pedal.py:53-55` (트래버스 + 오픈파일럿 롱 + 페달) |

#### 감속제어

| 설정 | 효과 없는 조건 (하나라도 참이면) | 화면에 나오는 이유 | 근거 |
|---|---|---|---|
| `VehicleNaviCanControl`<br>차량 내비 CAN 감속 적용 모드 | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `openpilot/selfdrive/carrot/carrot_serv.py:321, 599, 615, 620, 638`<br>`opendbc_repo/opendbc/car/hyundai/carstate.py:249, 717`<br>`opendbc_repo/opendbc/car/hyundai/carstate.py:804-812, 852, 1092` (speedBumpDistance·speedLimitDistance·vehicleNaviActive를 채우는 곳은 현대뿐) |
| `VehicleNaviSchoolZoneControl`<br>차량 내비 어린이보호구역 30km/h 제한 | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `openpilot/selfdrive/carrot/carrot_serv.py:322, 608`<br>`opendbc_repo/opendbc/car/hyundai/carstate.py:250, 725` |
| `VehicleNaviDecelCancel`<br>차량 내비 감속 중지 요청 | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `opendbc_repo/opendbc/car/hyundai/carstate.py:737`<br>읽는 곳이 현대 코드뿐(위 줄) |
| `VehicleNaviDecelCancelBox`<br>감속 중지: 박스형 카메라 | 1. 현대·기아 아님<br>2. VehicleNaviDecelCancel = 0 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 차량 내비 감속 취소(VehicleNaviDecelCancel)가 꺼져 있습니다. | `opendbc_repo/opendbc/car/hyundai/carstate.py:737-742` (cancel = VehicleNaviDecelCancel 이고 … 일 때만)<br>읽는 곳이 현대 코드뿐 |
| `VehicleNaviDecelCancelMobileZone`<br>감속 중지: 이동식 단속 구간 | 1. 현대·기아 아님<br>2. VehicleNaviDecelCancel = 0 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 차량 내비 감속 취소(VehicleNaviDecelCancel)가 꺼져 있습니다. | `opendbc_repo/opendbc/car/hyundai/carstate.py:737-742` (cancel = VehicleNaviDecelCancel 이고 … 일 때만)<br>읽는 곳이 현대 코드뿐 |
| `VehicleNaviDecelCancelBump`<br>감속 중지: 과속방지턱 | 1. 현대·기아 아님<br>2. VehicleNaviDecelCancel = 0 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 차량 내비 감속 취소(VehicleNaviDecelCancel)가 꺼져 있습니다. | `opendbc_repo/opendbc/car/hyundai/carstate.py:737-742` (cancel = VehicleNaviDecelCancel 이고 … 일 때만)<br>읽는 곳이 현대 코드뿐 |
| `VehicleNaviDecelCancelUnknown`<br>감속 중지: 과속카메라 종류 미탐지 건 [실험] | 1. 현대·기아 아님<br>2. VehicleNaviDecelCancel = 0 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 차량 내비 감속 취소(VehicleNaviDecelCancel)가 꺼져 있습니다. | `opendbc_repo/opendbc/car/hyundai/carstate.py:737-742` (cancel = VehicleNaviDecelCancel 이고 … 일 때만)<br>읽는 곳이 현대 코드뿐 |
| `VehicleNaviDecelCancelEarlyWarning`<br>감속 중지: 경고 조기 시작 보정 [실험] | 1. 현대·기아 아님<br>2. VehicleNaviDecelCancel = 0 | 1. 현대·기아 차에서만 쓰입니다.<br>2. 차량 내비 감속 취소(VehicleNaviDecelCancel)가 꺼져 있습니다. | `opendbc_repo/opendbc/car/hyundai/carstate.py:737-742` (cancel = VehicleNaviDecelCancel 이고 … 일 때만)<br>읽는 곳이 현대 코드뿐 |
| `VehicleNaviSectionAvgControl`<br>차량 내비 구간단속 평균속도 제어 | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `opendbc_repo/opendbc/car/hyundai/carstate.py:749`<br>읽는 곳이 현대 코드뿐(위 줄) |
| `VehicleSpeedCameraControlMode`<br>차량 수신 과속카메라 감속(항상 적용) | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `openpilot/selfdrive/carrot/carrot_serv.py:323, 589-593` (CS.speedLimitDistance > 0 필요)<br>`opendbc_repo/opendbc/car/hyundai/carstate.py:852` (speedLimitDistance는 현대만 채움; 테슬라는 speedLimit만 채워 조건 불충족) |
| `VehicleSpeedCameraDistanceTime`<br>차량 과속카메라 가상거리 시간(6.0초) | 1. 현대·기아 아님 | 1. 현대·기아 차에서만 쓰입니다. | `opendbc_repo/opendbc/car/hyundai/carstate.py:247, 711`<br>읽는 곳이 현대 코드뿐(위 줄) |

## 미확인·표시하지 않는 설정

확실하지 않거나 조건을 판정할 정보가 없어 회색으로 바꾸지 않은 것들이다.

| 설정 | 의심한 조건 | 표시하지 않는 이유 |
|---|---|---|
| `CruiseSpeedUnitBasic` | 크루즈 버튼 모드 일부에서만 쓰임 | `openpilot/selfdrive/car/cruise.py:451`에서 읽어 모든 버튼 모드의 올림 단위로 씀(조사 에이전트 결론이 틀림). 효과 있음 |
| `LaneChangeBsmAbort` | `ObdControl` 꺼지면 무효 | `openpilot/selfdrive/controls/lib/desire_helper.py:153` 차로 변경 판단에서도 쓰임(`openpilot/selfdrive/carrot/obd_control.py:984`만이 아님). 효과 있음 |
| 외부 계기판 HUD 세부값 (`ClusterHud*` 하위) | `ClusterHud` 꺼지면 무효 | `tools/jetlink/hud_protocol.py`가 `ClusterHud`와 따로 읽음. `ClusterHudVehicleSlot1-4`·`ClusterHudScreenMode`·`ShowCameraWithCluster`도 같은 이유로 미확인 |
| `CruiseOnDist`, `AutoGasCancelSpeed`, `SoftHoldOnCancel`, `AutoGasTokSpeed` | 오토크루즈 꺼짐·트래버스 롱 | `openpilot/selfdrive/car/cruise.py`의 오토크루즈 분기가 얽혀 모든 경로를 확인 못 함. 미확인 |
| `CruiseCoastingPercent` | 오픈파일럿 롱 아님 | 플래너 값이라 차종 조건만으로 단정하지 않음. 미확인 |
| `LaneChangeFastCarWarn` | `blindspotApproach`가 없는 차 | `blindspotApproach`를 채우는 차량 코드를 못 찾았지만 다른 경로가 없다고 확정 못 함. 미확인 |
| `TFollowGap4`, `MyDrivingMode` | 일부 모드에서 무효 | 제안된 규칙이 코드와 달랐음. 효과 있음 |
| `TrafficLightDetectMode` | `MyDrivingMode` 4 + 자동 끔 | 조건이 운전 모드 자동 전환과 얽힘. 미확인 |
| `AChangeCostStarting`, `TrafficStopDistanceAdjust`, `CruiseMaxVals0..6`, `DynamicTFollowLC` | ACC 모드에서만 쓰임 | 모드는 주행 중 바뀌는 값이라 설정만으로 판정 못 함 |
| `LatMpc*Cost`, `LatMpcInputOffset`, `PathOffset`, `AdjustLaneOffset` | 레인리스 모드 | LFA 길게 누르기 예외가 있음. 미확인 |
| `ClampEnable` | 보정 세기 0 + 레인리스 | 일부 경로만 확인. 미확인 |
| `AutoTurnControlTurnEnd`, `MapTurnSpeedFactor` | 각각 `AutoTurnControl`·`TurnSpeedControlMode` 값 | 모든 분기를 다 확인 못 함(디버그 출력에는 남음). 미확인 |
| `AutoNaviSpeed*` 하위, `LaneLineCheck` | 없음 | 깔끔한 조건이 없음. 효과 있음으로 둠 |
| `LfaButtonMode`, `HyundaiCameraSCC` | 현대·기아 아님 | 블루투스 리모컨 매핑·표시 이름 같은 남는 효과가 있음 |
| `DriverMonitoringMode`, `SimulationIgnorePhoneDM` | `DriverMonitoringEnabled` 0 | 꺼진 동안 다른 경로 확인 못 함. 미확인 |
| `NavdyAmbientDarkOff` | 내비 출처 2 + 앰비언트 모듈 0 | 미확인 |
| 기기 종류별 화면 설정 (C3·C4) | 다른 기기 | 차량 정보가 아니라 기기 정보가 필요한데 아직 안 보냄 |
| `NNFF` ("모델 없음") | NNFF 켬인데 모델 없음 | 회색이면 값을 못 바꿔 켠 토글을 끌 수 없게 갇힘. 조향각 차·쉐보레 선택 조건만 씀 |
| `TraversePedalTap` 페달 조건 | 페달 없음 | 페달 유무를 차량 정보로 안 보냄. 트래버스 롱 조건만 씀 |
| `CruiseButtonTest1-3` 오픈파일럿 롱 조건 | 현대 + 오픈파일럿 롱 | 현대 아님만 씀. 롱 조건은 버튼 시험 경로를 다 확인 못 함 |
| `AccelForce` 페달 조건, `StoppingAccel` 볼트 페달 롱 | 페달이 덮어씀 | 페달·`PEDAL_LONG` 플래그를 차량 정보로 안 보냄 |
| `Lead2Predecel`, `CutInEarlyBrake` 브랜드 | GM 아님 | `hidden_brands`가 이미 다른 브랜드에서 숨김 |
| `VehicleSpeedCameraControlMode` (테슬라) | — | 테슬라도 `speedLimit`을 채우지만 `speedLimitDistance`를 안 채워 조건이 안 섬. 현대 아님 규칙 그대로 둠 |

## 검증한 것과 못 한 것

- 맥 단위 시험
  - `openpilot/selfdrive/carrot/web/tests/settings_inactive.test.mjs`: 조건 판정, 카탈로그 규칙 형식, 모든 이름 붙은 조건이 쓰임.
  - `openpilot/selfdrive/carrot/server/tests/test_settings_vehicle_facts.py`: CarParams → 차량 정보.
- 맥 미리보기에서 세 경우의 회색·접기·되돌아오기·저장 막힘을 확인했다: 가짜 트래버스(NNFF 0/1, 커스텀 토크 0/1), 아이오닉5 PE 각도 제어, 차량 정보 없음.
- 실제 콤마에서 `CarParamsPersistent`로 나오는 차량 정보(특히 `nnff_model`)와 실기기 화면은 확인하지 않았다.
