#!/usr/bin/env python3
import gc

from openpilot.system.hardware import HARDWARE, TICI
from openpilot.common.realtime import set_core_affinity
from openpilot.common.display_scheduling import DisplayScheduler
from openpilot.selfdrive.ui.carrot_ui_sched import ensure_ui_sched_other
from openpilot.system.ui.lib.application import gui_app, trim_heap
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.impact_dashcam import ImpactDashcamPrompt

BIG_UI = gui_app.big_ui()
# The manager preimports this module before forking. Only retain the active display's widgets.
if BIG_UI:
  from openpilot.selfdrive.ui.layouts.main import MainLayout
else:
  from openpilot.selfdrive.ui.mici.layouts.main import MiciMainLayout


def main():
  # C3/C3X는 core7을 추가로 사용하고, C4를 포함한 TICI 계열 온로드 UI 워커는 SCHED_OTHER/nice19로 리틀 코어와 core6을 공유한다.
  c3 = TICI and HARDWARE.get_device_type() in ('tici', 'tizi')
  scheduler = DisplayScheduler(6, enabled=TICI, include_little=TICI, extra_onroad_cores=(7,) if c3 else ())
  # GC는 계속 끈다 — 기존 config_realtime_process가 하던 GC pause(프레임
  # 히치) 방지는 유지해야 한다.
  gc.disable()
  # Offroad power-save offlines cores4..7; bootstrap on always-online core0.
  set_core_affinity([0])
  # SCHED_OTHER 계약 명시 적용 + readback 검증 (실패는 fail-stop)
  ensure_ui_sched_other()
  scheduler.update(False, force=True)

  gui_app.init_window("UI")
  if BIG_UI:
    MainLayout()
  else:
    MiciMainLayout()
  impact_prompt = ImpactDashcamPrompt()
  trim_heap()

  for rendered in gui_app.render():
    ui_state.update()
    ss, cs = ui_state.sm["selfdriveState"], ui_state.sm["carState"]
    urgent = ss.alertSize.raw != 0 or ss.alertHudVisual.raw != 0 or cs.leftBlindspot or cs.rightBlindspot
    gui_app.set_engaged_throttle(ui_state.engaged, urgent)
    scheduler.update(ui_state.started)
    if rendered:
      impact_prompt.render()


if __name__ == "__main__":
  main()
