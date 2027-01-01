from __future__ import annotations

import unittest
from types import SimpleNamespace


class TestEv4DashcamButtonToggle(unittest.TestCase):
  def _load(self):
    try:
      from opendbc.car.structs import car
      from openpilot.selfdrive.selfdrived.selfdrived import (
        DASHCAM_TOGGLE_COOLDOWN_S,
        DashcamButtonToggle,
      )
      return car.CarState.ButtonEvent.Type, DashcamButtonToggle, DASHCAM_TOGGLE_COOLDOWN_S
    except Exception as exc:
      self.skipTest(f"selfdrived unavailable in this env: {exc}")

  def test_five_cancel_presses_toggles_both_directions_with_safety_guards(self) -> None:
    ButtonType, DashcamButtonToggle, cooldown_s = self._load()
    btn_cancel = [SimpleNamespace(type=ButtonType.cancel, pressed=True)]
    btn_cancel_rel = [SimpleNamespace(type=ButtonType.cancel, pressed=False)]
    btn_res = [SimpleNamespace(type=ButtonType.accelCruise, pressed=True)]
    btn_blink = [SimpleNamespace(type=ButtonType.leftBlinker, pressed=True)]

    tog = DashcamButtonToggle()

    # 1) 4 presses do not trigger
    for i in range(4):
      act, tgt = tog.update(
        btn_cancel, now=10.0 + i * 0.3, v_ego=0.0, standstill=True,
        engaged=False, long_active=False, cruise_enabled=False, passive=False, dashcam_only=False,
      )
      self.assertEqual((act, tgt), (None, None))
      # Release events are ignored
      act_r, tgt_r = tog.update(
        btn_cancel_rel, now=10.1 + i * 0.3, v_ego=0.0, standstill=True,
        engaged=False, long_active=False, cruise_enabled=False, passive=False, dashcam_only=False,
      )
      self.assertEqual((act_r, tgt_r), (None, None))

    # Another cruise button (RES) resets the streak
    tog.update(
      btn_res, now=11.3, v_ego=0.0, standstill=True,
      engaged=False, long_active=False, cruise_enabled=False, passive=False, dashcam_only=False,
    )
    act, tgt = tog.update(
      btn_cancel, now=11.5, v_ego=0.0, standstill=True,
      engaged=False, long_active=False, cruise_enabled=False, passive=False, dashcam_only=False,
    )
    self.assertEqual((act, tgt), (None, None))

    # 2) While moving (v_ego=10 m/s), 5 presses are BLOCKED with blocked_moving
    tog2 = DashcamButtonToggle()
    res = (None, None)
    for i in range(5):
      res = tog2.update(
        btn_cancel, now=20.0 + i * 0.25, v_ego=10.0, standstill=False,
        engaged=False, long_active=False, cruise_enabled=False, passive=False, dashcam_only=False,
      )
    self.assertEqual(res, ("blocked_moving", None))

    # 3) While cruise is still active even at standstill, 5 presses are BLOCKED
    res = (None, None)
    for i in range(5):
      res = tog2.update(
        btn_cancel, now=25.0 + i * 0.25, v_ego=0.0, standstill=True,
        engaged=True, long_active=True, cruise_enabled=True, passive=False, dashcam_only=False,
      )
    self.assertEqual(res, ("blocked_moving", None))

    # 4) Stopped + cruise disengaged + blinker active (blinkers do NOT reset streak!) -> toggles to Dashcam (False)
    tog3 = DashcamButtonToggle()
    res = (None, None)
    for i in range(5):
      if i == 2:
        tog3.update(
          btn_blink, now=30.0 + i * 0.25 - 0.05, v_ego=0.0, standstill=True,
          engaged=False, long_active=False, cruise_enabled=False, passive=False, dashcam_only=False,
        )
      res = tog3.update(
        btn_cancel, now=30.0 + i * 0.25, v_ego=0.0, standstill=True,
        engaged=False, long_active=False, cruise_enabled=False, passive=False, dashcam_only=False,
      )
    self.assertEqual(res, ("toggle", False))

    # 5) Cooldown (10s) prevents immediate re-trigger on extra taps
    res_cool = (None, None)
    for i in range(5):
      res_cool = tog3.update(
        btn_cancel, now=32.0 + i * 0.2, v_ego=0.0, standstill=True,
        engaged=False, long_active=False, cruise_enabled=False, passive=True, dashcam_only=False,
      )
    self.assertEqual(res_cool, (None, None))

    # 6) After cooldown in Dashcam Mode (passive=True), 5x CANCEL restores Openpilot Mode (True)
    t_back = 31.0 + cooldown_s + 1.0
    res_back = (None, None)
    for i in range(5):
      res_back = tog3.update(
        btn_cancel, now=t_back + i * 0.25, v_ego=0.0, standstill=True,
        engaged=False, long_active=False, cruise_enabled=False, passive=True, dashcam_only=False,
      )
    self.assertEqual(res_back, ("toggle", True))

    # 7) Too slow (> 2.5s window) does NOT trigger
    tog4 = DashcamButtonToggle()
    res_slow = (None, None)
    for i in range(5):
      res_slow = tog4.update(
        btn_cancel, now=100.0 + i * 0.8, v_ego=0.0, standstill=True,
        engaged=False, long_active=False, cruise_enabled=False, passive=False, dashcam_only=False,
      )
    self.assertEqual(res_slow, (None, None))

    # 8) Glitch debounce (<60ms) does NOT double-count a single press
    tog5 = DashcamButtonToggle()
    for i in range(5):
      res_deb = tog5.update(
        btn_cancel, now=200.0 + i * 0.02, v_ego=0.0, standstill=True,
        engaged=False, long_active=False, cruise_enabled=False, passive=False, dashcam_only=False,
      )
    self.assertEqual(res_deb, (None, None))

    # 9) Unsupported dashcamOnly car returns blocked_unsupported
    tog6 = DashcamButtonToggle()
    res_unsup = (None, None)
    for i in range(5):
      res_unsup = tog6.update(
        btn_cancel, now=300.0 + i * 0.2, v_ego=0.0, standstill=True,
        engaged=False, long_active=False, cruise_enabled=False, passive=True, dashcam_only=True,
      )
    self.assertEqual(res_unsup, ("blocked_unsupported", None))


if __name__ == "__main__":
  unittest.main()
