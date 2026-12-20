#!/usr/bin/env python3
import gc
import os
import sys
import time

from openpilot.cereal import messaging
from openpilot.common.display_scheduling import DisplayScheduler, LITTLE_CORES, malloc_trim_now
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.main import MainLayout
from openpilot.selfdrive.ui.mici.layouts.main import MiciMainLayout
from openpilot.selfdrive.ui.ui_state import ui_state

BIG_UI = gui_app.big_ui()


def main():
  # Disable cyclic GC during UI rendering to prevent frame hitches; collect gently when offroad.
  gc.disable()
  if COMMA_HARDWARE:
    try:
      os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
      os.sched_setaffinity(0, set(LITTLE_CORES))
    except OSError:
      pass
  # Short GIL switch interval keeps worker threads responsive without holding off the renderer
  sys.setswitchinterval(0.001)

  # Onroad: SCHED_OTHER nice 19 on {0,1,2,3,6} so UI never preempts RT card/controlsd/modeld.
  # Offroad: returns to little cores {0,1,2,3} cleanly across power-save CPU hotplug.
  display_sched = DisplayScheduler(onroad_core=6, enabled=COMMA_HARDWARE, include_little=True)
  display_sched.update(onroad=False, force=True)

  gui_app.init_window("UI")
  if BIG_UI:
    MainLayout()
  else:
    MiciMainLayout()

  pm = messaging.PubMaster(['uiDebug'])
  last_offroad_gc = time.monotonic()
  for should_render, frame_time, cpu_time in gui_app.render():
    extra_start = time.monotonic()
    ui_state.update()
    onroad = bool(ui_state.started)
    display_sched.update(onroad=onroad)

    if not onroad and (extra_start - last_offroad_gc) >= 30.0:
      gc.collect(0)
      malloc_trim_now()
      last_offroad_gc = extra_start

    if should_render:
      extra_cpu = time.monotonic() - extra_start
      msg = messaging.new_message('uiDebug')
      msg.uiDebug.cpuTimeMillis = (cpu_time + extra_cpu) * 1000
      msg.uiDebug.frameTimeMillis = frame_time * 1000
      pm.send('uiDebug', msg)


if __name__ == "__main__":
  main()
