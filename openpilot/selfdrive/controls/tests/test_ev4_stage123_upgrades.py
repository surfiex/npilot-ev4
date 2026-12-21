import json
import os
import tempfile
import unittest
from types import SimpleNamespace

from openpilot.common import npilot_error_log as errlog
from openpilot.selfdrive.controls.neokii.atc_controller import (
  ATC_MODE_OFF,
  AutoOvertakeConfig,
  Ev4AtcController,
)
from openpilot.selfdrive.controls.neokii.ev4_adas_navi import Ev4AdasNaviManager
from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState, TurzxHudController, TurzxHudRenderer
from openpilot.selfdrive.controls.ntune import GroupType, NTUNE_SCHEMA


def _pack_0a0(fl_kph: float, fr_kph: float, rl_kph: float, rr_kph: float, wd3: int, wd4: int) -> bytes:
  b = bytearray(24)
  b[7] = ((wd4 & 0x3) << 6) | ((wd3 & 0x3) << 4)
  for idx, spd in enumerate((fl_kph, fr_kph, rl_kph, rr_kph)):
    raw = int(round(spd / 0.03125)) & 0x3FFF
    b[8 + idx * 2:10 + idx * 2] = raw.to_bytes(2, "little")
  return bytes(b)


def _pack_3a5(d_m: float, y_m: float, v_rel_ms: float, vcnt: int = 30) -> bytes:
  ld = int(round(d_m / 0.05)) & 0x1FFF
  lr = int(round(y_m / 0.05))
  if lr < 0:
    lr = (lr + 0x1000) & 0xFFF
  vr = int(round(v_rel_ms / 0.01))
  if vr < 0:
    vr = (vr + 0x4000) & 0x3FFF
  val = (ld << 63) | (lr << 76) | (vr << 88)
  b = bytearray(val.to_bytes(16, "little"))
  b[5] = vcnt & 0xFF
  return bytes(b)


class TestEv4Stage123Upgrades(unittest.TestCase):
  def test_ntune_schema_contains_new_keys(self):
    common_keys = {item["key"] for item in NTUNE_SCHEMA[GroupType.COMMON]}
    scc_keys = {item["key"] for item in NTUNE_SCHEMA[GroupType.SCC]}
    self.assertIn("navSoundMode", common_keys)
    self.assertIn("cutinAlertSound", common_keys)
    self.assertIn("autoOvertakeMultiRadar", common_keys)
    self.assertIn("ev4MultiRadarCutin", scc_keys)

  def test_error_log_noise_and_duplicate_suppression(self):
    with tempfile.TemporaryDirectory() as td:
      old_env = os.environ.get("NPILOT_ERROR_LOG_DIR")
      os.environ["NPILOT_ERROR_LOG_DIR"] = td
      errlog._err_dedup_state.clear()
      try:
        for msg in ("Received NACK from ublox", "Error storing almanac"):
          rec_noise = json.dumps({
            "ctx": {"daemon": "pigeond"},
            "level": "ERROR",
            "filename": "pigeond.py",
            "lineno": 157,
            "msg": msg,
          })
          for _ in range(5):
            errlog.append_error_record(rec_noise)
        self.assertEqual([p for p in os.listdir(td) if p.startswith("error_")], [])

        rec_real = json.dumps({
          "ctx": {"daemon": "selfdrived"},
          "level": "ERROR",
          "filename": "selfdrived.py",
          "lineno": 410,
          "msg": "commIssue sample",
        })
        for _ in range(10):
          errlog.append_error_record(rec_real)
        logs = [p for p in os.listdir(td) if p.startswith("error_")]
        self.assertEqual(len(logs), 1)
        with open(os.path.join(td, logs[0]), encoding="utf-8") as f:
          lines = f.read().strip().splitlines()
        self.assertEqual(len(lines), 1)
      finally:
        if old_env is None:
          os.environ.pop("NPILOT_ERROR_LOG_DIR", None)
        else:
          os.environ["NPILOT_ERROR_LOG_DIR"] = old_env

  def test_0a0_wheel_direction_and_rollback(self):
    mgr = Ev4AdasNaviManager()
    t = 100.0
    mgr.update_vehicle_state(v_ego_ms=10.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, gear_str="drive", now=t)
    mgr.feed_frame(0, 0x0A0, _pack_0a0(36, 36, 36, 36, 1, 1), now=t)
    ch = mgr.to_dict(t)["chassis"]
    self.assertEqual(ch["wheel_dir"], "forward")
    self.assertFalse(ch["wheel_rollback"])

    # Rolling backward while gear is drive -> rollback detected!
    mgr.feed_frame(0, 0x0A0, _pack_0a0(1.2, 1.2, 1.2, 1.2, 2, 2), now=t + 0.1)
    ch2 = mgr.to_dict(t + 0.1)["chassis"]
    self.assertEqual(ch2["wheel_dir"], "reverse")
    self.assertTrue(ch2["wheel_rollback"])

    # Moving in reverse gear -> reverse but NOT unintended rollback
    mgr.update_vehicle_state(v_ego_ms=1.5, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, gear_str="reverse", now=t + 0.2)
    mgr.feed_frame(0, 0x0A0, _pack_0a0(5.0, 5.0, 5.0, 5.0, 2, 2), now=t + 0.2)
    ch3 = mgr.to_dict(t + 0.2)["chassis"]
    self.assertEqual(ch3["wheel_dir"], "reverse")
    self.assertFalse(ch3["wheel_rollback"])

    # Standstill (0, 0)
    mgr.feed_frame(0, 0x0A0, _pack_0a0(0, 0, 0, 0, 0, 0), now=t + 0.3)
    ch4 = mgr.to_dict(t + 0.3)["chassis"]
    self.assertEqual(ch4["wheel_dir"], "standstill")

  def test_multi_radar_cutin_detection_and_false_positive_rejection(self):
    mgr = Ev4AdasNaviManager()
    t = 200.0
    mgr.update_vehicle_state(v_ego_ms=25.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=1.0, gear_str="drive", now=t)

    # 1. Stationary guardrail (v_rel = -25.0 => v_abs = 0.0) moving slightly in y -> NEVER cut-in!
    for i in range(8):
      ti = t + i * 0.05
      mgr.feed_frame(1, 0x3A6, _pack_3a5(20.0 - i * 0.8, 2.2 - i * 0.1, -25.0, vcnt=40), now=ti)
    self.assertFalse(mgr.to_dict(t + 0.35)["multi_radar"]["cutin"]["active"])

    # 2. Parallel adjacent car in left lane (y=3.2m, v_lat=0) -> NEVER cut-in, DOES populate left_lane slow!
    t2 = 205.0
    mgr.update_vehicle_state(v_ego_ms=25.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=0.0, gear_str="drive", now=t2)
    for i in range(7):
      ti = t2 + i * 0.05
      mgr.feed_frame(1, 0x3A7, _pack_3a5(38.0, 3.2, -5.0, vcnt=35), now=ti)
    mr2 = mgr.to_dict(t2 + 0.30)["multi_radar"]
    self.assertFalse(mr2["cutin"]["active"])
    self.assertAlmostEqual(mr2["left_lane"]["front_slow_dist_m"], 38.0, delta=0.5)
    self.assertAlmostEqual(mr2["left_lane"]["front_slow_v_kph"], 72.0, delta=1.0)

    # 3. Real cutting-in vehicle from left lane (y: 2.5m -> 1.4m over 0.45s, v_inward ~2.4 m/s, d=22m, v_rel=-5 m/s)
    t3 = 210.0
    mgr.update_vehicle_state(v_ego_ms=25.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=0.5, gear_str="drive", now=t3)
    for i in range(10):
      ti = t3 + i * 0.05
      y_cur = 2.5 - i * 0.12
      mgr.feed_frame(1, 0x3A8, _pack_3a5(22.0 - i * 0.25, y_cur, -5.0, vcnt=35), now=ti)
    ci = mgr.to_dict(t3 + 0.45)["multi_radar"]["cutin"]
    self.assertTrue(ci["active"])
    self.assertEqual(ci["side"], "left")
    self.assertGreater(ci["v_inward_ms"], 0.45)

    # 4. Ego blinker active -> suppresses cut-in immediately
    mgr.update_vehicle_state(v_ego_ms=25.0, left_blinker=True, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=0.5, gear_str="drive", now=t3 + 0.50)
    self.assertFalse(mgr.to_dict(t3 + 0.50)["multi_radar"]["cutin"]["active"])

    # 5. Aggressive fast-diving cut-in from right (reproduces 0000001d--78 0x3b3: y=-5.5 -> -3.4m, d=7.2m, v_rel=-6.2m/s)
    #    triggers early BEFORE crossing 2.75m, and stays active in inner handover zone (y=-0.9m, d=3.5m) until SCC locks on.
    t4 = 220.0
    mgr.update_vehicle_state(v_ego_ms=27.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=0.0, gear_str="drive", now=t4)
    for i in range(12):
      ti = t4 + i * 0.05
      y_cur = -5.5 + i * 0.19  # ends at -3.41m (v_inward ~3.8 m/s, inward_travel ~2.1m)
      mgr.feed_frame(1, 0x3B3, _pack_3a5(11.0 - i * 0.30, y_cur, -6.2, vcnt=200), now=ti)
    ci_dive = mgr.to_dict(t4 + 0.55)["multi_radar"]["cutin"]
    self.assertTrue(ci_dive["active"])
    self.assertEqual(ci_dive["side"], "right")
    self.assertLessEqual(ci_dive["dist_m"], 8.5)

    # Continue diving into inner handover zone (<1.15m, d=3.5m) -> must NOT drop prematurely
    for i in range(12, 24):
      ti = t4 + i * 0.05
      y_cur = min(-0.9, -3.41 + (i - 11) * 0.22)
      mgr.feed_frame(1, 0x3B3, _pack_3a5(max(3.5, 7.7 - (i - 11) * 0.35), y_cur, -3.0, vcnt=200), now=ti)
    ci_inner = mgr.to_dict(t4 + 1.15)["multi_radar"]["cutin"]
    self.assertTrue(ci_inner["active"])
    self.assertEqual(ci_inner["side"], "right")

    # Steady normal in-lane lead (y=-0.2m, no inward travel) AND meandering in-lane lead (y: +0.60 -> +0.02m,
    # never originated outside our lane >= 1.35m) must NEVER trigger false inner_cutin!
    t5 = 230.0
    mgr.update_vehicle_state(v_ego_ms=25.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=0.0, gear_str="drive", now=t5)
    for i in range(12):
      ti = t5 + i * 0.05
      mgr.feed_frame(1, 0x3B4, _pack_3a5(18.0, -0.2, -2.0, vcnt=200), now=ti)
    self.assertFalse(mgr.to_dict(t5 + 0.55)["multi_radar"]["cutin"]["active"])
    t5b = 235.0
    mgr.update_vehicle_state(v_ego_ms=17.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=0.0, gear_str="drive", now=t5b)
    for i in range(12):
      ti = t5b + i * 0.05
      y_meander = max(0.02, 0.60 - i * 0.055)
      mgr.feed_frame(1, 0x3B9, _pack_3a5(34.0 - i * 0.3, y_meander, -6.0, vcnt=180), now=ti)
    self.assertFalse(mgr.to_dict(t5b + 0.55)["multi_radar"]["cutin"]["active"])

    # Fast-overtaking car pulling away (d=20m, v_rel=+3.8 m/s) merging ahead must NOT trigger phantom braking cut-in
    t6 = 240.0
    mgr.update_vehicle_state(v_ego_ms=27.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=0.0, gear_str="drive", now=t6)
    for i in range(10):
      ti = t6 + i * 0.05
      mgr.feed_frame(1, 0x3B5, _pack_3a5(20.0 + i * 0.19, 2.3 - i * 0.11, 3.8, vcnt=200), now=ti)
    self.assertFalse(mgr.to_dict(t6 + 0.45)["multi_radar"]["cutin"]["active"])

    # 6. Low-speed city congestion cut-in (18 km/h = 5.0 m/s, target 11 km/h => v_rel=-1.9 m/s, d=12m) MUST trigger early!
    t7 = 250.0
    mgr.update_vehicle_state(v_ego_ms=5.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=1.0, gear_str="drive", now=t7)
    for i in range(8):
      ti = t7 + i * 0.05
      y_cur = -2.2 + i * 0.10  # moves inward from -2.2m to -1.5m (v_inward ~2.0 m/s)
      mgr.feed_frame(1, 0x3B6, _pack_3a5(12.0 - i * 0.08, y_cur, -1.9, vcnt=120), now=ti)
    ci_low = mgr.to_dict(t7 + 0.35)["multi_radar"]["cutin"]
    self.assertTrue(ci_low["active"])
    self.assertTrue(ci_low["alert"])
    self.assertEqual(ci_low["side"], "right")

    # 7. Gentle curve (curv=-0.0030, steer=-12 deg): parallel right-lane car stays quiet, real cutting-in car triggers!
    #    Simulate yaw_rate_dps = -deg(0.0030 * 15.0) = -2.58 deg/s via chassis
    mgr.chassis._yaw_rate_dps = -2.58
    mgr.chassis._ts_04a = 260.5
    t8 = 260.0
    mgr.update_vehicle_state(v_ego_ms=15.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=-12.0, gear_str="drive", now=t8)
    for i in range(10):
      ti = t8 + i * 0.05
      d_c = 18.0 - i * 0.10
      # Constant y_lane = -3.2m => y_rel = -3.2 + 0.5*(-0.0030)*d^2
      y_rel_par = -3.2 + 0.5 * (-0.0030) * d_c * d_c
      mgr.feed_frame(1, 0x3B7, _pack_3a5(d_c, y_rel_par, -2.0, vcnt=180), now=ti)
      ev_par = mgr.to_dict(ti)["multi_radar"]
      self.assertFalse(ev_par["cutin"]["active"])
    # Now real right-lane car genuinely cuts in across curve (y_lane: -2.4m -> -1.4m)
    t9 = 262.0
    mgr.chassis._ts_04a = 262.5
    mgr.update_vehicle_state(v_ego_ms=15.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=-12.0, gear_str="drive", now=t9)
    ci_curve_hit = False
    for i in range(12):
      ti = t9 + i * 0.05
      d_c = 16.0 - i * 0.10
      y_lane_ci = -2.4 + i * 0.09
      y_rel_ci = y_lane_ci + 0.5 * (-0.0030) * d_c * d_c
      mgr.feed_frame(1, 0x3B8, _pack_3a5(d_c, y_rel_ci, -2.0, vcnt=180), now=ti)
      ev_c = mgr.to_dict(ti)["multi_radar"]["cutin"]
      if ev_c["active"]:
        ci_curve_hit = True
        self.assertEqual(ev_c["side"], "right")
        break
    self.assertTrue(ci_curve_hit)

  def test_cutin_soundd_modes_beep_chime_voice_and_cooldown(self):
    from unittest.mock import patch
    from openpilot.selfdrive.ui.soundd import Soundd, AudibleAlert
    s = Soundd()
    for key in (
      "beep_cutin_left", "beep_cutin_right",
      "chime_cutin_left", "chime_cutin_right",
      "voice_cutin_left", "voice_cutin_right",
      "hkmc_cutin_left", "hkmc_cutin_right",
    ):
      self.assertIn(key, s.loaded_nav_cues, f"missing WAV asset: {key}")

    s.current_alert = AudibleAlert.none
    s.user_volume_scale = 1.0
    class _MockSM(dict):
      def __init__(self, data, alive):
        super().__init__(data)
        self.alive = alive

    sm_mad = _MockSM(
      {"selfdriveState": SimpleNamespace(enabled=False, active=True)},
      {"selfdriveState": True, "naviData": False},
    )
    # Test all 7 user modes: 0=off, 1=beep, 2=chime, 3=voice, 4=hkmc ccNC, 5=EV4 car speaker only, 6=car speaker + voice
    for mode, expected_prefix, expect_car_shm in (
      (0, None, False),
      (1, "beep", False),
      (2, "chime", False),
      (3, "voice", False),
      (4, "hkmc", False),
      (5, None, True),
      (6, "voice", True),
    ):
      s.cutin_alert_sound = mode
      s._cue_sound_key = None
      s._cue_last_played.clear()
      s._prev_cutin_side = ""
      s._last_cue_poll = 0.0
      side = "left" if mode % 2 == 1 else "right"
      shm_payload = {"multi_radar": {"cutin": {"active": True, "alert": True, "side": side, "dist_m": 14.0}}}
      with patch("openpilot.selfdrive.ui.soundd.read_ev4_adas_navi_shm", return_value=shm_payload), \
           patch("openpilot.selfdrive.ui.soundd.read_ev4_atc_status_shm", return_value=None), \
           patch("openpilot.selfdrive.ui.soundd.read_cits_stop_status_shm", return_value=None), \
           patch("openpilot.selfdrive.ui.soundd._write_ev4_cutin_car_chime_shm") as mock_car_shm:
        s.poll_nav_cues(sm_mad, now=100.0 + mode * 10.0)
      if expected_prefix is None:
        self.assertIsNone(s._cue_sound_key)
      else:
        self.assertEqual(s._cue_sound_key, f"{expected_prefix}_cutin_{side}")
      if expect_car_shm:
        mock_car_shm.assert_called_once()
      else:
        mock_car_shm.assert_not_called()

    # Cooldown prevents rapid re-fire within 4.5s on same side (mode=6 just played "right" at t=160.0), then allows after 5.0s
    s.cutin_alert_sound = 1
    s._cue_sound_key = None
    self.assertFalse(s.trigger_cutin_cue("right", now=162.0))
    self.assertTrue(s.trigger_cutin_cue("right", now=166.0))

    # Independent playback fix: nav_sound_mode == 0 must NOT silence cutinAlertSound audio in get_sound_data!
    import numpy as np
    s.nav_sound_mode = 0
    s.cutin_alert_sound = 1
    s._cue_last_played.clear()
    self.assertTrue(s.trigger_cutin_cue("left", now=200.0))
    pcm = s.get_sound_data(2048)
    self.assertGreater(float(np.max(np.abs(pcm))), 0.01)

    # Suppress cut-in audio when a closer leadOne is already ahead (lead=8m vs cutin=22m) OR driver is braking/gassing
    s._cue_sound_key = None
    s._cue_last_played.clear()
    s._prev_cutin_side = ""
    s._last_cue_poll = 0.0
    sm_lead_closer = _MockSM(
      {
        "selfdriveState": SimpleNamespace(enabled=True, active=True),
        "radarState": SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=8.0)),
        "carState": SimpleNamespace(brakePressed=False, gasPressed=False, leftBlinker=False, rightBlinker=False),
      },
      {"selfdriveState": True, "radarState": True, "carState": True, "naviData": False},
    )
    far_ci = {"multi_radar": {"cutin": {"active": True, "alert": True, "side": "left", "dist_m": 22.0}}}
    with patch("openpilot.selfdrive.ui.soundd.read_ev4_adas_navi_shm", return_value=far_ci), \
         patch("openpilot.selfdrive.ui.soundd.read_ev4_atc_status_shm", return_value=None), \
         patch("openpilot.selfdrive.ui.soundd.read_cits_stop_status_shm", return_value=None):
      s.poll_nav_cues(sm_lead_closer, now=210.0)
    self.assertIsNone(s._cue_sound_key)

    sm_braking = _MockSM(
      {
        "selfdriveState": SimpleNamespace(enabled=True, active=True),
        "radarState": SimpleNamespace(leadOne=SimpleNamespace(present=False, dRel=0.0)),
        "carState": SimpleNamespace(brakePressed=True, gasPressed=False, leftBlinker=False, rightBlinker=False),
      },
      {"selfdriveState": True, "radarState": True, "carState": True, "naviData": False},
    )
    near_ci = {"multi_radar": {"cutin": {"active": True, "alert": True, "side": "right", "dist_m": 10.0}}}
    with patch("openpilot.selfdrive.ui.soundd.read_ev4_adas_navi_shm", return_value=near_ci), \
         patch("openpilot.selfdrive.ui.soundd.read_ev4_atc_status_shm", return_value=None), \
         patch("openpilot.selfdrive.ui.soundd.read_cits_stop_status_shm", return_value=None):
      s.poll_nav_cues(sm_braking, now=211.0)
    self.assertIsNone(s._cue_sound_key)

  def test_cutin_shyness_0x1ea_fusion_web_preview_and_drive_summary(self):
    from openpilot.selfdrive.controls.controlsd import compute_cutin_shyness_offset
    from openpilot.selfdrive.controls.neokii.ntune_web import _resolve_preview_wav_path
    from openpilot.selfdrive.controls.neokii.drive_summary import DriveSessionAccumulator

    # 1) Cut-in lateral shyness: right cut-in -> -0.16m LEFT; blocked opposite side or solid line -> 0.0
    ev4_r = {
      "multi_radar": {"cutin": {"active": True, "side": "right", "dist_m": 10.0, "y_lat_m": -1.5}, "left_lane": {"close_blocking": False, "min_abs_y_near": 0.0}, "right_lane": {"close_blocking": True}},
      "rear_radar": {"left": {"oem_bsd": False}, "front_left": {"blocking": False}, "right": {"oem_bsd": False}, "front_right": {"blocking": False}},
      "lane_cam": {"left_solid": False, "left_style": "dashed", "right_solid": False, "right_style": "dashed"},
    }
    self.assertAlmostEqual(compute_cutin_shyness_offset(ev4_r, v_ego=15.0, lane_changing=False), -0.16, places=3)
    ev4_r_blk = dict(ev4_r, rear_radar={"left": {"oem_bsd": True}, "front_left": {"blocking": False}})
    self.assertEqual(compute_cutin_shyness_offset(ev4_r_blk, v_ego=15.0, lane_changing=False), 0.0)
    ev4_r_sol = dict(ev4_r, lane_cam={"left_solid": True, "left_style": "solid"})
    self.assertEqual(compute_cutin_shyness_offset(ev4_r_sol, v_ego=15.0, lane_changing=False), 0.0)

    # 2) 0x1EA close-range (1.0..6.2m) front-corner bumper cut-in fusion catches nose-in & rejects guardrails/pass-by
    mgr = Ev4AdasNaviManager()
    t0 = 300.0
    mgr.update_vehicle_state(v_ego_ms=6.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=1.0, gear_str="drive", now=t0)
    for i in range(8):
      ti = t0 + i * 0.05
      # Left front-corner car diving in at d=3.8m, lat=2.6m -> 1.55m
      mgr.rear_radar.update_from_decoded(lf_detect=1, lf_dist_m=3.8 - i * 0.02, lf_lat_m=2.6 - i * 0.15, rf_detect=0, rf_dist_m=0.0, rf_lat_m=0.0, now=ti)
    ci_1ea = mgr.to_dict(t0 + 0.35)["multi_radar"]["cutin"]
    self.assertTrue(ci_1ea["active"])
    self.assertEqual(ci_1ea["source"], "front_corner_1ea")
    self.assertEqual(ci_1ea["side"], "left")

    # Guardrail (lat=0.0) or fast overtaking pass-by (d_rate=-4.5 m/s) must NOT trigger
    mgr2 = Ev4AdasNaviManager()
    mgr2.update_vehicle_state(v_ego_ms=20.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, steer_deg=0.0, gear_str="drive", now=t0)
    for i in range(8):
      ti = t0 + i * 0.05
      mgr2.rear_radar.update_from_decoded(lf_detect=1, lf_dist_m=5.5 - i * 0.25, lf_lat_m=2.5 - i * 0.12, rf_detect=1, rf_dist_m=3.0, rf_lat_m=0.0, now=ti)
    self.assertFalse(mgr2.to_dict(t0 + 0.35)["multi_radar"]["cutin"]["active"])

    # 3) Web WAV preview whitelist rejects traversal & serves valid cut-in assets
    self.assertIsNotNone(_resolve_preview_wav_path("beep_cutin_left"))
    self.assertIsNotNone(_resolve_preview_wav_path("voice_cutin_right"))
    self.assertIsNotNone(_resolve_preview_wav_path("hkmc_cutin_left"))
    self.assertIsNotNone(_resolve_preview_wav_path("hkmc_cutin_right"))
    self.assertIsNone(_resolve_preview_wav_path("../engage"))
    self.assertIsNone(_resolve_preview_wav_path("nonexistent"))

    # 4) DriveSessionAccumulator records cut-in telemetry cleanly
    acc = DriveSessionAccumulator(car="KIA_EV4")
    from unittest.mock import patch
    shm_ci = {"chassis": {"available": False}, "multi_radar": {"cutin": {"active": True, "alert": True, "side": "right", "dist_m": 9.2, "source": "front_corner_1ea"}}}
    cs_mock = SimpleNamespace(vEgo=10.0, aEgo=-2.1, canValid=True, steeringAngleDeg=0.0, steeringRateDeg=0.0, steeringTorque=0.0, steeringPressed=False, brakePressed=False, gasPressed=False, leftBlinker=False, rightBlinker=False)
    cc_mock = SimpleNamespace(enabled=True, latActive=True, longActive=True)
    with patch("openpilot.selfdrive.controls.neokii.drive_summary.read_ev4_adas_navi_shm", return_value=shm_ci):
      acc.feed(0.3, car_state=cs_mock, car_control=cc_mock)
    summ = acc.to_dict()
    self.assertEqual(summ["cutin"]["events"], 1)
    self.assertEqual(summ["cutin"]["right"], 1)
    self.assertEqual(summ["cutin"]["front_corner_1ea_events"], 1)
    self.assertAlmostEqual(summ["cutin"]["min_dist_m"], 9.2, places=1)
    self.assertAlmostEqual(summ["cutin"]["max_decel_ms2"], 2.1, places=2)


  def test_auto_overtake_multi_radar_anti_futile_and_close_block(self):
    atc = Ev4AtcController()
    ot_cfg = AutoOvertakeConfig(enabled=True, min_speed_kph=60.0, fast_speed_diff_kph=15.0, slow_time_s=10.0, multi_radar_guard=True)
    cs = SimpleNamespace(
      vEgo=96.0 / 3.6, canValid=True, gearShifter="drive",
      steeringPressed=False, brakePressed=False, gasPressed=False,
      steerFaultTemporary=False, steerFaultPermanent=False, steeringAngleDeg=0.0,
      leftBlindspot=False, rightBlindspot=False, leftBlinker=False, rightBlinker=False,
      vCruiseCluster=100.0, cruiseState=SimpleNamespace(enabled=True, speedCluster=100.0 / 3.6, speed=100.0 / 3.6),
    )
    lead = SimpleNamespace(leadOne=SimpleNamespace(present=True, radar=True, dRel=55.0, vLead=74.0 / 3.6))

    # Left lane has a slow vehicle (75 km/h at 45m) -> should block futile overtake!
    ev4_futile = {
      "tbt": {"active": False, "direction": "none", "dist_m": 0.0, "label": "", "mode": "stock"},
      "adasis": {"available": True, "link_class": 1, "road_class": 1, "tunnel_active": False, "stub_dist_m": 0.0},
      "lane_cam": {"available": True, "left_style": "dashed", "right_style": "dashed", "left_solid": False, "right_solid": False, "lane_pos_valid": True, "current_lane": 2, "lane_count": 3},
      "rear_radar": {"left": {"far_approach": False}, "right": {"far_approach": False}, "front_left": {"blocking": False}, "front_right": {"blocking": False}},
      "multi_radar": {"available": True, "left_lane": {"close_blocking": False, "front_slow_dist_m": 45.0, "front_slow_v_kph": 75.0}, "right_lane": {"close_blocking": False, "front_slow_dist_m": 0.0, "front_slow_v_kph": 0.0}},
    }
    t = 100.0
    dec = None
    for _ in range(12):
      t += 0.2
      dec = atc.update(cs, True, now=t, ev4_shm=ev4_futile, nda_shm={}, cits_shm={}, radar_state=lead, v_cruise_kph=100.0, cruise_enabled=True, atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False)
    self.assertIsNotNone(dec)
    self.assertFalse(dec.gates_clear)
    self.assertIn("헛추월", dec.blocked_reason)

    # Clear left lane -> overtake allowed after continuous 0.8s left-clear confirmation!
    ev4_futile["multi_radar"]["left_lane"]["front_slow_dist_m"] = 0.0
    ev4_futile["multi_radar"]["left_lane"]["front_slow_v_kph"] = 0.0
    dec2 = None
    for _ in range(5):
      t += 0.2
      dec2 = atc.update(cs, True, now=t, ev4_shm=ev4_futile, nda_shm={}, cits_shm={}, radar_state=lead, v_cruise_kph=100.0, cruise_enabled=True, atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False)
    self.assertIsNotNone(dec2)
    self.assertTrue(dec2.active)
    self.assertTrue(dec2.gates_clear)
    self.assertEqual(dec2.action, "overtake_left")

  def test_hud_wireless_stream_slots_and_cutin_render(self):
    ctrl = TurzxHudController(params=SimpleNamespace(get=lambda *_a: None, get_bool=lambda *_a: False))
    self.assertTrue(ctrl.register_stream_client(fps=10, quality=80, max_clients=2))
    self.assertTrue(ctrl.register_stream_client(fps=10, quality=80, max_clients=2))
    self.assertFalse(ctrl.register_stream_client(fps=10, quality=80, max_clients=2))
    ctrl.unregister_stream_client()
    ctrl.unregister_stream_client()
    self.assertEqual(ctrl.get_status()["stream_clients"], 0)

    r = TurzxHudRenderer()
    st = HudTelemetryState("KIA EV4")
    st.onroad = True
    st.enabled = True
    st.lat_active = True
    st.long_active = True
    st.v_kph = 88.0
    st.set_kph = 100.0
    st.gear = "D"
    st.apply_ev4_adas_navi({"multi_radar": {"cutin": {"active": True, "alert": True, "stage": "entering", "side": "left", "dist_m": 11.5, "ttc_s": 2.1}}})
    st.side_vehicles = [{"side": -1, "d_rel": 11.5, "v_rel": -3.0}]
    for theme in ("dark", "light"):
      im = r.render(st, {"page": 1, "theme": theme})
      self.assertEqual(im.size, (1920, 462))

  def test_modeld_capnp_vcruise_and_dh_update_no_invalid_fields(self):
    # Guard against accessing non-existent capnp fields (e.g. selfdriveState.vCruise) in modeld.py
    import pathlib
    modeld_src = (pathlib.Path(__file__).resolve().parents[2] / "modeld" / "modeld.py").read_text(encoding="utf-8")
    self.assertNotIn("sm['selfdriveState'].vCruise", modeld_src)
    self.assertNotIn('sm["selfdriveState"].vCruise', modeld_src)
    # Also verify _resolve_v_cruise_kph ignores V_CRUISE_UNSET (255.0)
    cs_unset = SimpleNamespace(vCruise=255.0, vCruiseCluster=255.0, cruiseState=SimpleNamespace(enabled=False, speed=0.0))
    on, spd = Ev4AtcController._resolve_v_cruise_kph(cs_unset, 255.0, False)
    self.assertFalse(on)
    self.assertEqual(spd, 0.0)

  def test_read_max_thermal_c_ignores_lmh_dcvs_and_prefers_cpu_gpu(self):
    from openpilot.selfdrive.controls.neokii.ntune_web import _read_max_thermal_c

    def _write_zone(root: str, idx: int, ztype: str, temp_mc: int) -> None:
      zdir = os.path.join(root, f"thermal_zone{idx}")
      os.makedirs(zdir, exist_ok=True)
      with open(os.path.join(zdir, "type"), "w", encoding="utf-8") as f:
        f.write(ztype + "\n")
      with open(os.path.join(zdir, "temp"), "w", encoding="utf-8") as f:
        f.write(str(temp_mc) + "\n")

    # comma4-style zones: lmh-dcvs fixed 75000 must be ignored; exact cpu/gpu-usr sensors take precedence
    with tempfile.TemporaryDirectory() as td:
      _write_zone(td, 1, "cpu0-silver-usr", 42800)
      _write_zone(td, 7, "cpu0-gold-usr", 44100)
      _write_zone(td, 11, "gpu0-usr", 41500)
      _write_zone(td, 33, "lmh-dcvs-01", 75000)
      _write_zone(td, 34, "lmh-dcvs-00", 75000)
      _write_zone(td, 35, "pm8998_tz", 50000)
      self.assertEqual(_read_max_thermal_c(td), 44.1)

    # Only lmh-dcvs virtual limit sensors present -> never report fake 75.0C
    with tempfile.TemporaryDirectory() as td:
      _write_zone(td, 33, "lmh-dcvs-01", 75000)
      _write_zone(td, 34, "lmh-dcvs-00", 75000)
      self.assertEqual(_read_max_thermal_c(td), 0.0)

    # Generic Linux CPU sensor fallback still works while ignoring lmh-dcvs
    with tempfile.TemporaryDirectory() as td:
      _write_zone(td, 0, "x86_pkg_temp", 51200)
      _write_zone(td, 1, "lmh-dcvs-00", 75000)
      self.assertEqual(_read_max_thermal_c(td), 51.2)

  def test_git_auto_updater_detects_external_pull_and_preserves_disarm(self):
    import threading
    from openpilot.selfdrive.controls.neokii.ntune_web import GitAutoUpdater

    head_box = {"commit": "01529cf39"}
    with tempfile.TemporaryDirectory() as td:
      updater = GitAutoUpdater(
        conf_path=td,
        params=SimpleNamespace(put_bool=lambda *_a, **_kw: None),
        repo_path=td,
        action_lock=threading.Lock(),
        write_lock=threading.Lock(),
        summary_collector=None,
        git_info_fn=lambda _p: {"commit": head_box["commit"]},
      )
      st0 = updater.get_payload()["status"]
      self.assertEqual(st0["boot_commit"], "01529cf39")
      self.assertEqual(st0["head_commit"], "01529cf39")
      self.assertFalse(st0["pending_reboot"])

      # Same commit with shorter prefix (7 chars vs 9 chars) must NOT trigger pending_reboot
      self.assertFalse(updater.sync_head_commit("01529cf"))
      self.assertFalse(updater.get_payload()["status"]["pending_reboot"])

      # External SSH git pull changes disk HEAD -> detected via check & sets pending_reboot
      head_box["commit"] = "946862f68"
      updater.record_manual_check({
        "ok": True,
        "behind": 0,
        "commits": [],
        "message": "이미 최신 커밋입니다.",
        "output": "",
      })
      st1 = updater.get_payload()["status"]
      self.assertEqual(st1["head_commit"], "946862f68")
      self.assertTrue(st1["pending_reboot"])
      self.assertTrue(st1["auto_reboot_armed"])
      self.assertIn("재부팅", st1["last_message"])

      # User manually disarms auto-reboot -> subsequent sync must NOT re-arm it
      updater.update_config({"auto_reboot_armed": False})
      self.assertFalse(updater.get_payload()["status"]["auto_reboot_armed"])
      self.assertTrue(updater.sync_head_commit("946862f68"))
      self.assertFalse(updater.get_payload()["status"]["auto_reboot_armed"])
      self.assertTrue(updater.get_payload()["status"]["pending_reboot"])


if __name__ == "__main__":
  unittest.main()
