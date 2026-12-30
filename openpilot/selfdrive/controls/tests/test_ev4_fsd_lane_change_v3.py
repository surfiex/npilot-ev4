import os
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import wave

from openpilot.cereal import log
from openpilot.common.basedir import BASEDIR
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.controlsd import LaneChangeEntryAssist, apply_overtake_pid_accel_ceiling
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.longitudinal_planner import compute_overtake_accel_ceiling
from openpilot.selfdrive.controls.neokii.atc_controller import (
  ATC_MODE_OFF,
  OVERTAKE_PROFILE_CHILL,
  OVERTAKE_PROFILE_HURRY,
  OVERTAKE_PROFILE_STANDARD,
  AutoOvertakeConfig,
  Ev4AtcController,
  compute_adaptive_safety_envelope,
)
from openpilot.selfdrive.controls.neokii.ev4_adas_navi import Ev4LaneCamDecoder, Ev4MultiRadarTracker
from openpilot.selfdrive.controls.neokii.fsd_telemetry import FsdTelemetryLogger, summarize_telemetry
from openpilot.selfdrive.controls.neokii.lane_planner import CornerLaneCenterGuard
from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState, TurzxHudRenderer
from openpilot.selfdrive.controls.ntune import GroupType, ntune_defaults
from openpilot.selfdrive.ui.soundd import Soundd

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection


def _cs(
  *,
  v_ego: float = 27.8,
  left_blinker: bool = False,
  right_blinker: bool = False,
  left_bsd: bool = False,
  right_bsd: bool = False,
  steering_pressed: bool = False,
  steering_torque: float = 0.0,
  steering_angle_deg: float = 0.0,
  lead_bars: int = 3,
):
  return SimpleNamespace(
    vEgo=v_ego,
    leftBlinker=left_blinker,
    rightBlinker=right_blinker,
    leftBlindspot=left_bsd,
    rightBlindspot=right_bsd,
    steeringPressed=steering_pressed,
    steeringTorque=steering_torque,
    steeringAngleDeg=steering_angle_deg,
    steerFaultTemporary=False,
    steerFaultPermanent=False,
    gearShifter="drive",
    canValid=True,
    leadDistanceBars=lead_bars,
    buttonEvents=[],
  )


def _model_geom(*, left_y0: float = -1.8, right_y0: float = 1.8, left_open: bool = True, right_open: bool = True):
  n = 33
  cur_l = [left_y0] * n
  cur_r = [right_y0] * n
  outer_l = [left_y0 - (3.6 if left_open else 0.5)] * n
  outer_r = [right_y0 + (3.6 if right_open else 0.5)] * n
  edge_l = [left_y0 - (3.8 if left_open else 0.4)] * n
  edge_r = [right_y0 + (3.8 if right_open else 0.4)] * n
  return SimpleNamespace(
    laneLines=[
      SimpleNamespace(y=outer_l),
      SimpleNamespace(y=cur_l),
      SimpleNamespace(y=cur_r),
      SimpleNamespace(y=outer_r),
    ],
    roadEdges=[SimpleNamespace(y=edge_l), SimpleNamespace(y=edge_r)],
    laneLineProbs=[0.8 if left_open else 0.0, 0.9, 0.9, 0.8 if right_open else 0.0],
  )


def _ev4_shm(
  *,
  left_style: str = "dashed",
  right_style: str = "dashed",
  current_lane: int = 2,
  lane_count: int = 3,
  link_class: int = 1,
  weather_code: int = 0,
  sensor_blocked: bool = False,
  tcs_state: int = 0,
  slip_active: bool = False,
  fresh_1b5: bool = False,
  left_qual: int = 3,
  right_qual: int = 3,
  curve_preview_kph: float = 0.0,
  curve_dist_m: float = 0.0,
  section_active: bool = False,
  section_limit_kph: float = 0.0,
  rear_left: dict | None = None,
  rear_right: dict | None = None,
  front_left_blk: bool = False,
  front_right_blk: bool = False,
  multi_radar: dict | None = None,
):
  l_solid = left_style in ("solid_white", "solid_yellow", "blue_solid")
  r_solid = right_style in ("solid_white", "solid_yellow", "blue_solid")
  return {
    "tbt": {"active": False, "direction": "none", "dist_m": 0.0, "label": "", "mode": "stock"},
    "adasis": {
      "available": True,
      "link_class": link_class,
      "road_class": 1 if link_class in (1, 2) else 4,
      "tunnel_active": False,
      "cam_active": False,
      "weather_code": weather_code,
      "sensor_blocked": sensor_blocked,
      "curve_preview_kph": curve_preview_kph,
      "curve_dist_m": curve_dist_m,
      "section_active": section_active,
      "section_limit_kph": section_limit_kph,
    },
    "chassis": {"slip_active": slip_active, "tcs_state": tcs_state},
    "tsr": {"aux_sign_code": 0, "section_alert": False},
    "section": {"active": section_active, "limit_kph": section_limit_kph},
    "lane_cam": {
      "available": True,
      "left_style": left_style,
      "right_style": right_style,
      "left_solid": l_solid,
      "right_solid": r_solid,
      "left_blue": left_style in ("blue_solid", "blue_dashed"),
      "right_blue": right_style in ("blue_solid", "blue_dashed"),
      "lane_pos_valid": 1 <= current_lane <= lane_count < 15,
      "current_lane": current_lane,
      "lane_count": lane_count,
      "fresh_1b5": fresh_1b5,
      "left_qual": left_qual,
      "right_qual": right_qual,
    },
    "rear_radar": {
      "left": rear_left or {"dist_m": 0.0, "closing_ms": 0.0, "rear_ttc_s": 99.0, "receding": False, "far_approach": False, "oem_bsd": False},
      "right": rear_right or {"dist_m": 0.0, "closing_ms": 0.0, "rear_ttc_s": 99.0, "receding": False, "far_approach": False, "oem_bsd": False},
      "front_left": {"blocking": front_left_blk},
      "front_right": {"blocking": front_right_blk},
    },
    "multi_radar": multi_radar or {},
  }


def _lead(present=True, radar=True, d_rel=55.0, v_kph=75.0, a_lead=0.0, l2=None):
  d = {
    "leadOne": {
      "present": present, "radar": radar, "dRel": d_rel,
      "vLead": v_kph / 3.6, "vLeadK": v_kph / 3.6, "aLead": a_lead, "aLeadK": a_lead,
    }
  }
  if l2 is not None:
    d["leadTwo"] = l2
  return d


class TestEv4FsdLaneChangeV3Wave1(unittest.TestCase):
  def test_3lane_radar_map_convoy_mutual_merge_pass_through_and_ntune_keys(self):
    tr = Ev4MultiRadarTracker()
    t = 100.0
    tr._last_rx_mono = t
    # 1) Convoy on right lane (-y_rel): 2 slow trucks at 20m & 50m (v_rel = -5 m/s -> ~72 kph vs 90 kph ego)
    tr._tracks[0x235] = [20.0, -3.4, -5.0, 80, 0.0, 5, t, "corner", -3.4]
    tr._tracks[0x236] = [50.0, -3.5, -5.0, 80, 0.0, 5, t, "corner", -3.5]
    # 2) Mutual merge from 2 lanes left (+y_rel = 6.2m moving inward at -0.8 m/s, y_init=7.0m -> inward travel 0.8m)
    tr._tracks[0x237] = [22.0, 6.2, 0.0, 80, -0.8, 6, t, "corner", 7.0]
    ev = tr.evaluate(t, v_ego_ms=25.0, steer_deg=0.0, yaw_rate_dps=0.0, left_blinker=False, right_blinker=False)
    self.assertTrue(ev["right_lane"]["convoy_active"])
    self.assertGreaterEqual(ev["right_lane"]["convoy_count"], 2)
    self.assertGreater(ev["right_lane"]["flow_kph"], 60.0)
    self.assertLess(ev["right_lane"]["flow_kph"], 80.0)
    self.assertTrue(ev["left_lane"]["mutual_merge"])

    # 3) Pass-through ready on left lane: single car at 10m pulling ahead fast (+4.5 m/s), no mutual merge
    tr2 = Ev4MultiRadarTracker()
    tr2._last_rx_mono = t
    tr2._tracks[0x235] = [10.0, 3.2, 4.5, 80, 0.0, 5, t, "corner", 3.2]
    ev2 = tr2.evaluate(t, v_ego_ms=25.0, steer_deg=0.0, yaw_rate_dps=0.0, left_blinker=False, right_blinker=False)
    self.assertTrue(ev2["left_lane"]["pass_through_ready"])
    self.assertFalse(ev2["left_lane"]["close_blocking"])

    # 4) Ev4LaneCamDecoder exports fresh_1b5
    cam = Ev4LaneCamDecoder()
    self.assertFalse(cam.to_dict(t)["fresh_1b5"])

    # 5) All 7 new v3 nTune schema keys present with expected defaults
    defs = ntune_defaults(GroupType.COMMON)
    self.assertEqual(defs["autoOvertakeProfile"], 1.0)
    self.assertEqual(defs["autoOvertakeGapSeek"], 1.0)
    self.assertEqual(defs["autoKeepRightEnabled"], 1.0)
    self.assertEqual(defs["autoMergeYieldEnabled"], 1.0)
    self.assertEqual(defs["autoOvertakeReturnRetryMax"], 2.0)
    self.assertEqual(defs["fsdLcEntryAssist"], 1.0)
    self.assertEqual(defs["fsdAdjacentShyness"], 1.0)

  def test_adaptive_safety_envelope_brake_first_reaccel_curve_and_section(self):
    # 1) Adaptive safety envelope grows with headway bars & high closing speed (d_brake_45)
    e_bar1 = compute_adaptive_safety_envelope(30.0, 22.0, lead_distance_bars=1)
    e_bar4 = compute_adaptive_safety_envelope(30.0, 22.0, lead_distance_bars=4)
    self.assertGreater(e_bar4["d_safe_m"], e_bar1["d_safe_m"])
    e_hard = compute_adaptive_safety_envelope(30.0, 5.0, lead_distance_bars=1)
    self.assertGreater(e_hard["d_brake_45_m"], e_hard["d_safe_m"])
    self.assertEqual(e_hard["d_safe_eff_m"], e_hard["d_brake_45_m"])

    ot_cfg = AutoOvertakeConfig(
      enabled=True, min_speed_kph=60.0, speed_drop_pct=10.0, max_drop_pct=30.0,
      fast_speed_diff_kph=20.0, slow_time_s=4.0, cooldown_s=20.0, return_right=True,
      profile=OVERTAKE_PROFILE_STANDARD,
    )
    cs = _cs(v_ego=98.0 / 3.6)
    ev_base = _ev4_shm(current_lane=2, lane_count=3)

    # 2) Brake-First freeze: lead braking at -2.2 m/s^2 -> blocks overtake completely!
    atc_bf = Ev4AtcController()
    t = 100.0
    for _ in range(12):
      t += 0.2
      d = atc_bf.update(cs, True, now=t, ev4_shm=ev_base, nda_shm={}, cits_shm={},
                        radar_state=_lead(True, True, 55.0, 74.0, a_lead=-2.2),
                        v_cruise_kph=100.0, cruise_enabled=True, atc_mode=ATC_MODE_OFF,
                        overtake_cfg=ot_cfg, publish_shm=False)
    self.assertFalse(d.active)
    self.assertIn("제동우선", d.blocked_reason)

    # 3) Lead Re-Accel Filter: lead accelerating at +0.5 m/s^2 -> suppresses overtake!
    atc_ra = Ev4AtcController()
    t = 200.0
    for _ in range(12):
      t += 0.2
      d = atc_ra.update(cs, True, now=t, ev4_shm=ev_base, nda_shm={}, cits_shm={},
                        radar_state=_lead(True, True, 55.0, 74.0, a_lead=0.5),
                        v_cruise_kph=100.0, cruise_enabled=True, atc_mode=ATC_MODE_OFF,
                        overtake_cfg=ot_cfg, publish_shm=False)
    self.assertFalse(d.active)

    # 4) ADASIS 0x094 curve preview ahead (75 kph curve at 180m while cruising at 100) -> suppresses overtake!
    atc_crv = Ev4AtcController()
    ev_crv = _ev4_shm(current_lane=2, lane_count=3, curve_preview_kph=75.0, curve_dist_m=180.0)
    t = 300.0
    for _ in range(12):
      t += 0.2
      d = atc_crv.update(cs, True, now=t, ev4_shm=ev_crv, nda_shm={}, cits_shm={},
                         radar_state=_lead(True, True, 55.0, 74.0),
                         v_cruise_kph=100.0, cruise_enabled=True, atc_mode=ATC_MODE_OFF,
                         overtake_cfg=ot_cfg, publish_shm=False)
    self.assertFalse(d.active)

    # 5) Smart Section-Speed Overtake: 100 kph section -> 88 kph lead suppressed, 75 kph truck allowed with boost=0!
    atc_sec1 = Ev4AtcController()
    ev_sec = _ev4_shm(current_lane=2, lane_count=3, section_active=True, section_limit_kph=100.0)
    t = 400.0
    for _ in range(25):
      t += 0.2
      d1 = atc_sec1.update(_cs(v_ego=88.0 / 3.6), True, now=t, ev4_shm=ev_sec, nda_shm={}, cits_shm={},
                           radar_state=_lead(True, True, 50.0, 88.0),
                           v_cruise_kph=100.0, cruise_enabled=True, atc_mode=ATC_MODE_OFF,
                           overtake_cfg=ot_cfg, publish_shm=False)
    self.assertFalse(d1.active)

    atc_sec2 = Ev4AtcController()
    t = 500.0
    for _ in range(12):
      t += 0.2
      d2 = atc_sec2.update(cs, True, now=t, ev4_shm=ev_sec, nda_shm={}, cits_shm={},
                           radar_state=_lead(True, True, 55.0, 75.0),
                           v_cruise_kph=100.0, cruise_enabled=True, atc_mode=ATC_MODE_OFF,
                           overtake_cfg=ot_cfg, publish_shm=False)
    self.assertTrue(d2.active)
    self.assertEqual(d2.action, "overtake_left")
    self.assertEqual(d2.overtake_boost_kph, 0.0)
    self.assertEqual(d2.overtake_accel_cap, 0.0)

  def test_profiles_rain_downgrade_odd_0x1b5_fresh_and_dm_alert(self):
    ot_hurry = AutoOvertakeConfig(
      enabled=True, min_speed_kph=60.0, fast_speed_diff_kph=20.0, slow_time_s=4.0,
      cooldown_s=20.0, boost_kph=12.0, profile=OVERTAKE_PROFILE_HURRY,
    )
    cs = _cs(v_ego=98.0 / 3.6)

    # 1) Rain (weather_code=1) downgrades Hurry -> Chill, forces boost=0 & accel_cap=0!
    atc_rain = Ev4AtcController()
    ev_rain = _ev4_shm(weather_code=1)
    t = 100.0
    for _ in range(14):  # 2.8s >= Chill fast_confirm_s (2.2s)
      t += 0.2
      d_r = atc_rain.update(cs, True, now=t, ev4_shm=ev_rain, nda_shm={}, cits_shm={},
                            radar_state=_lead(True, True, 50.0, 72.0),
                            v_cruise_kph=100.0, cruise_enabled=True, atc_mode=ATC_MODE_OFF,
                            overtake_cfg=ot_hurry, publish_shm=False)
    self.assertEqual(d_r.profile, OVERTAKE_PROFILE_CHILL)
    self.assertEqual(d_r.odd_degraded_reason, "우천 안정모드")
    self.assertEqual(d_r.overtake_boost_kph, 0.0)
    self.assertEqual(d_r.overtake_accel_cap, 0.0)

    # 2) Snow/Ice (weather_code=2), DM alert, and fresh_1b5 sustained low qual -> hard pause!
    for label, ev_bad, dm_flag in (
      ("snow", _ev4_shm(weather_code=2), False),
      ("dm", _ev4_shm(), True),
      ("fresh_1b5_low", _ev4_shm(fresh_1b5=True, left_qual=1, right_qual=1), False),
    ):
      atc_b = Ev4AtcController()
      t = 200.0
      for _ in range(10):
        t += 0.2
        db = atc_b.update(cs, True, now=t, ev4_shm=ev_bad, nda_shm={}, cits_shm={},
                          radar_state=_lead(True, True, 50.0, 72.0),
                          v_cruise_kph=100.0, cruise_enabled=True, atc_mode=ATC_MODE_OFF,
                          overtake_cfg=ot_hurry, dm_alert=dm_flag, publish_shm=False)
      self.assertFalse(db.active, f"expected hard ODD pause for {label}")
      self.assertTrue(bool(db.odd_degraded_reason), f"missing odd_degraded_reason for {label}")

    # 3) Missing 0x1B5 (fresh_1b5=False, even if left_qual=0) MUST NOT false-block!
    atc_ok = Ev4AtcController()
    ev_no1b5 = _ev4_shm(fresh_1b5=False, left_qual=0, right_qual=0)
    t = 300.0
    for _ in range(10):
      t += 0.2
      dok = atc_ok.update(cs, True, now=t, ev4_shm=ev_no1b5, nda_shm={}, cits_shm={},
                          radar_state=_lead(True, True, 50.0, 72.0),
                          v_cruise_kph=100.0, cruise_enabled=True, atc_mode=ATC_MODE_OFF,
                          overtake_cfg=ot_hurry, publish_shm=False)
    self.assertTrue(dok.active)
    self.assertEqual(dok.action, "overtake_left")

  def test_unforgiving_right_return_bsd_retry_handover_wav_and_soundd(self):
    ot_cfg = AutoOvertakeConfig(
      enabled=True, min_speed_kph=60.0, fast_speed_diff_kph=20.0, slow_time_s=3.0,
      cooldown_s=20.0, return_right=True, return_retry_max=2, profile=OVERTAKE_PROFILE_STANDARD,
    )
    atc = Ev4AtcController()
    t = 100.0
    ev_l2 = _ev4_shm(current_lane=2, lane_count=3)
    for _ in range(10):
      t += 0.2
      atc.update(_cs(v_ego=98.0 / 3.6), True, now=t, ev4_shm=ev_l2, nda_shm={}, cits_shm={},
                 radar_state=_lead(True, True, 50.0, 72.0), v_cruise_kph=100.0, cruise_enabled=True,
                 atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False)
    atc.notify_lane_change_completed("overtake_left", t)

    # 1) Receding right rear vehicle at 16m (< 24.9m) MUST STILL BLOCK right return (unforgiving!)
    ev_rec_close = _ev4_shm(
      current_lane=1, lane_count=3, left_style="solid_white", right_style="dashed",
      rear_right={"dist_m": 16.0, "closing_ms": -3.0, "rear_ttc_s": 99.0, "receding": True, "far_approach": False, "oem_bsd": False},
    )
    cs_pass = _cs(v_ego=108.0 / 3.6)
    for _ in range(45):  # 9.0s (> 5.0s hold + 1.5s confirm)
      t += 0.2
      d_blk = atc.update(cs_pass, True, now=t, ev4_shm=ev_rec_close, nda_shm={}, cits_shm={},
                         radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
                         atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False)
      self.assertFalse(d_blk.active)

    # 2) Right clears -> latches overtake_return_right; then right BSD triggers 3 times -> retries 1/2, 2/2, then manual_return!
    ev_clear = _ev4_shm(current_lane=1, lane_count=3, left_style="solid_white", right_style="dashed")
    for retry_idx in (1, 2, 3):
      # Wait clear confirmation -> triggers overtake_return_right
      d_ret = None
      for _ in range(25):
        t += 0.2
        d_ret = atc.update(cs_pass, True, now=t, ev4_shm=ev_clear, nda_shm={}, cits_shm={},
                           radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
                           atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False)
        if d_ret.active and d_ret.action == "overtake_return_right":
          break
      self.assertIsNotNone(d_ret)
      self.assertTrue(d_ret.active)
      self.assertEqual(d_ret.action, "overtake_return_right")

      # Right BSD suddenly pops up during return -> immediate unforgiving abort!
      t += 0.2
      d_ab = atc.update(_cs(v_ego=108.0 / 3.6, right_bsd=True), True, now=t, ev4_shm=ev_clear, nda_shm={}, cits_shm={},
                        radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
                        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False)
      self.assertFalse(d_ab.active)
      if retry_idx <= 2:
        self.assertEqual(d_ab.overtake_stage, "returning_backoff")
        self.assertIn(f"({retry_idx}/2)", d_ab.hud_badge)
        # Advance past 3.0s backoff
        for _ in range(16):
          t += 0.2
          atc.update(cs_pass, True, now=t, ev4_shm=ev_clear, nda_shm={}, cits_shm={},
                     radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
                     atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False)
      else:
        self.assertEqual(d_ab.overtake_stage, "manual_return")
        self.assertTrue(d_ab.manual_return_alert)
        self.assertEqual(d_ab.hud_badge, "우측 직접 복귀")

    # 3) Verify real 48kHz mono 16-bit WAV assets exist & Soundd triggers voice_overtake_return_manual!
    npilot_dir = os.path.join(BASEDIR, "openpilot/selfdrive/assets/sounds/npilot")
    for fn in ("chime_overtake_return_manual.wav", "voice_overtake_return_manual.wav"):
      fp = os.path.join(npilot_dir, fn)
      self.assertTrue(os.path.isfile(fp), f"missing {fp}")
      with wave.open(fp, "rb") as wf:
        self.assertEqual(wf.getnchannels(), 1)
        self.assertEqual(wf.getsampwidth(), 2)
        self.assertEqual(wf.getframerate(), 48000)
        self.assertGreater(wf.getnframes(), 10000)

    s = Soundd()
    s.nav_sound_mode = 2
    s.user_volume_scale = 1.0
    class _FakeSM:
      alive = {"selfdriveState": True, "naviData": False}
      def __getitem__(self, _k):
        return SimpleNamespace(enabled=True, active=True)
    with patch("openpilot.selfdrive.ui.soundd.read_ev4_atc_status_shm", return_value={"active": False, "phase": "manual_return", "manual_return_alert": True}), \
         patch("openpilot.selfdrive.ui.soundd.read_cits_stop_status_shm", return_value=None):
      s.poll_nav_cues(_FakeSM(), now=200.0)
    self.assertEqual(s._cue_sound_key, "voice_overtake_return_manual")

  def test_keep_right_merge_yield_gap_seek_pass_through_and_punch_accel(self):
    ot_cfg = AutoOvertakeConfig(
      enabled=True, min_speed_kph=60.0, fast_speed_diff_kph=20.0, slow_time_s=4.0,
      cooldown_s=20.0, return_right=True, boost_kph=10.0, profile=OVERTAKE_PROFILE_STANDARD,
      gap_seek=True, keep_right=True, merge_yield=True,
    )

    # 1) Keep-Right: empty Lane 1 on 3-lane highway for >12s -> keep_right_return!
    atc_kr = Ev4AtcController()
    ev_l1 = _ev4_shm(current_lane=1, lane_count=3, left_style="solid_white", right_style="dashed")
    t = 100.0
    d_kr = None
    for _ in range(65):  # 13.0s
      t += 0.2
      d_kr = atc_kr.update(_cs(v_ego=100.0 / 3.6), True, now=t, ev4_shm=ev_l1, nda_shm={}, cits_shm={},
                           radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
                           atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False)
    self.assertTrue(d_kr.active)
    self.assertEqual(d_kr.action, "keep_right_return")
    self.assertEqual(d_kr.side, "right")
    self.assertIn("1차로 양보", d_kr.hud_badge)

    # 2) Merge Yield: outermost lane (3/3) with right merging car -> merge_yield_left!
    atc_my = Ev4AtcController()
    ev_l3 = _ev4_shm(current_lane=3, lane_count=3, left_style="dashed", right_style="dashed", front_right_blk=True)
    t = 200.0
    d_my = None
    for _ in range(6):  # 1.2s >= 0.6s confirm
      t += 0.2
      d_my = atc_my.update(_cs(v_ego=90.0 / 3.6), True, now=t, ev4_shm=ev_l3, nda_shm={}, cits_shm={},
                           radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
                           atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False)
    self.assertTrue(d_my.active)
    self.assertEqual(d_my.action, "merge_yield_left")
    self.assertEqual(d_my.side, "left")
    self.assertIn("합류차 양보", d_my.hud_badge)

    # 3) Active Gap-Seeking Yield (-6 kph) when waiting left for fast approaching car
    atc_gs = Ev4AtcController()
    ev_gs = _ev4_shm(
      current_lane=2, lane_count=3,
      rear_left={"dist_m": 25.0, "closing_ms": 5.0, "rear_ttc_s": 5.0, "receding": False, "far_approach": True, "oem_bsd": False},
    )
    t = 300.0
    for _ in range(12):
      t += 0.2
      d_gs = atc_gs.update(_cs(v_ego=98.0 / 3.6), True, now=t, ev4_shm=ev_gs, nda_shm={}, cits_shm={},
                           radar_state=_lead(True, True, 55.0, 74.0), v_cruise_kph=100.0, cruise_enabled=True,
                           atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False)
    self.assertTrue(d_gs.active)
    self.assertFalse(d_gs.gates_clear)
    self.assertEqual(d_gs.gap_seek_mode, "yield")
    self.assertLess(d_gs.gap_seek_offset_kph, -3.0)
    self.assertEqual(d_gs.hud_badge, "갭 정렬 감속")

    # 4) Pass-Through Launch shortens post-BSD clear hold in DesireHelper (1.0s -> 0.35s)
    dh = DesireHelper(enable_atc=True)
    md = _model_geom()
    ev_pt = _ev4_shm(multi_radar={"left_lane": {"pass_through_ready": True, "close_blocking": False, "mutual_merge": False}})
    t = 400.0
    dh.update(_cs(v_ego=25.0, left_bsd=True), True, 0.0, modeldata=md, now=t, ev4_shm=ev_pt, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
    self.assertEqual(dh.left_bsd_hold, 20)
    t += DT_MDL
    dh.update(_cs(v_ego=25.0, left_bsd=False), True, 0.0, modeldata=md, now=t, ev4_shm=ev_pt, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
    self.assertEqual(dh.left_bsd_hold, 7)  # 0.35s!

    # 5) Overtake Punch Acceleration ceiling unlocks 0.325 -> 1.15 m/s^2 in BOTH longitudinal_planner & controlsd!
    atc_punch = {"overtake_stage": "passing", "overtake_accel_cap": 1.15}
    lead_clear = SimpleNamespace(present=False, dRel=0.0)
    a_new, punch_on = compute_overtake_accel_ceiling(
      0.325, atc_punch, v_cruise_initialized=True, force_decel=False,
      cutin_obs=None, target_lane_obs=None, desired_curv=0.0002, curve_offset=0.0, lead_one=lead_clear,
    )
    self.assertTrue(punch_on)
    self.assertAlmostEqual(a_new, 1.15, places=2)

    # Blocked if close lead (< 55m) or sharp curve!
    a_blk, punch_off = compute_overtake_accel_ceiling(
      0.325, atc_punch, v_cruise_initialized=True, force_decel=False,
      cutin_obs=None, target_lane_obs=None, desired_curv=0.0002, curve_offset=0.0,
      lead_one=SimpleNamespace(present=True, dRel=35.0),
    )
    self.assertFalse(punch_off)
    self.assertAlmostEqual(a_blk, 0.325, places=3)

    lo, hi = apply_overtake_pid_accel_ceiling(
      (-3.5, 0.325), atc_punch, long_active=True, lead_one=lead_clear, desired_curv=0.0002,
    )
    self.assertAlmostEqual(lo, -3.5, places=2)
    self.assertAlmostEqual(hi, 1.15, places=2)

    # 6) Passing speed margin: cruising 100 behind 96 kph truck -> boosts to +11 (111 kph = +15 over truck!)
    atc_pm = Ev4AtcController()
    t = 500.0
    ot_slow = AutoOvertakeConfig(
      enabled=True, min_speed_kph=60.0, speed_drop_pct=5.0, max_drop_pct=30.0,
      fast_speed_diff_kph=0.0, slow_time_s=3.0, boost_kph=10.0, profile=OVERTAKE_PROFILE_STANDARD,
    )
    for _ in range(18):
      t += 0.2
      atc_pm.update(_cs(v_ego=94.0 / 3.6), True, now=t, ev4_shm=_ev4_shm(current_lane=2, lane_count=3),
                    nda_shm={}, cits_shm={}, radar_state=_lead(True, True, 45.0, 96.0),
                    v_cruise_kph=100.0, cruise_enabled=True, atc_mode=ATC_MODE_OFF,
                    overtake_cfg=ot_slow, publish_shm=False)
    # Also verify minimum passing boost calculation when target is 96 kph & set_kph is 100 kph
    b_kph, a_cap = atc_pm._compute_passing_boost_and_accel(
      ot_slow,
      {"name": "Standard", "boost_cap_kph": 15.0, "pass_margin_kph": 15.0, "accel_cap_ms2": 1.15},
      100.0, 96.0,
      rain_mode=False, cam_or_section=False, lead_present=False, lead_d_rel=0.0, curv_abs=0.0, stage="passing",
    )
    self.assertAlmostEqual(b_kph, 11.0, places=1)
    self.assertAlmostEqual(a_cap, 1.15, places=2)

  def test_phase3_entry_assist_sign_imu_governor_and_adjacent_shyness(self):
    # 1) LaneChangeEntryAssist: LEFT = negative curv, RIGHT = positive curv, bounded <= 0.00035
    ea = LaneChangeEntryAssist(dt=0.01)
    md_open = _model_geom(left_y0=-1.8, right_y0=1.8)
    out_l = 0.0
    for _ in range(60):  # 0.60s (past 0.15s start + 0.30s ramp)
      out_l = ea.update(
        enabled=True, lat_active=True, lc_state=LaneChangeState.laneChangeStarting,
        lc_dir=LaneChangeDirection.left, v_ego=27.8, e2e_curv=0.0, model_v2=md_open,
        abort_guard_active=False, steering_pressed=False, lat_g=0.03, yaw_rate_dps=0.5,
      )
    self.assertLess(out_l, -0.00020)
    self.assertGreaterEqual(out_l, -0.00036)

    # IMU 0x04A lateral-G fade: at 0.14G -> fades to 0.0!
    for _ in range(50):
      out_g = ea.update(
        enabled=True, lat_active=True, lc_state=LaneChangeState.laneChangeStarting,
        lc_dir=LaneChangeDirection.left, v_ego=27.8, e2e_curv=0.0, model_v2=md_open,
        abort_guard_active=False, steering_pressed=False, lat_g=0.14, yaw_rate_dps=0.5,
      )
    self.assertAlmostEqual(out_g, 0.0, places=4)

    # RIGHT = positive curv, and immediately resets to 0.0 on abort guard!
    ea.reset()
    out_r = 0.0
    for _ in range(60):
      out_r = ea.update(
        enabled=True, lat_active=True, lc_state=LaneChangeState.laneChangeStarting,
        lc_dir=LaneChangeDirection.right, v_ego=27.8, e2e_curv=0.0, model_v2=md_open,
        abort_guard_active=False, steering_pressed=False, lat_g=0.02, yaw_rate_dps=0.2,
      )
    self.assertGreater(out_r, 0.00020)
    self.assertLessEqual(out_r, 0.00036)
    out_ab = ea.update(
      enabled=True, lat_active=True, lc_state=LaneChangeState.laneChangeStarting,
      lc_dir=LaneChangeDirection.right, v_ego=27.8, e2e_curv=0.0, model_v2=md_open,
      abort_guard_active=True, steering_pressed=False, lat_g=0.02, yaw_rate_dps=0.2,
    )
    self.assertEqual(out_ab, 0.0)

    # 2) CornerLaneCenterGuard + Adjacent Vehicle Lateral Shyness (-0.22m -> steers LEFT < 0,
    #    while raw left-line barrier STILL pushes RIGHT > 0!)
    def _clg_md(l_y0, r_y0):
      return SimpleNamespace(
        laneLines=[
          SimpleNamespace(y=[l_y0 - 3.6] * 33),
          SimpleNamespace(y=[l_y0] * 33, x=[float(i) for i in range(33)]),
          SimpleNamespace(y=[r_y0] * 33, x=[float(i) for i in range(33)]),
          SimpleNamespace(y=[r_y0 + 3.6] * 33),
        ],
        laneLineProbs=[0.8, 0.95, 0.95, 0.8],
        laneLineStds=[0.2, 0.1, 0.1, 0.2],
        roadEdges=[SimpleNamespace(y=[l_y0 - 3.0] * 33), SimpleNamespace(y=[r_y0 + 3.0] * 33)],
        roadEdgeStds=[0.2, 0.2],
        position=None,
      )

    g = CornerLaneCenterGuard(dt=0.01)
    md_ctr = _clg_md(-1.8, 1.8)
    delta_shy = 0.0
    for _ in range(120):
      delta_shy = g.update(
        active=True, v_ego=27.8, e2e_curv=0.0, model_v2=md_ctr,
        lane_changing=False, camera_offset=0.0, center_gain=1.0, straight_deadzone=0.12,
        shyness_offset_m=-0.22,
      )
    self.assertLess(delta_shy, -1e-5)  # Gently shifts LEFT away from close right truck!

    # If car approaches left line closely (raw_l_y0 = -0.95m < LINE_BARRIER_M=1.25m), barrier overrides shyness & steers RIGHT (>0)!
    g_bar = CornerLaneCenterGuard(dt=0.01)
    md_left_close = _clg_md(-0.95, 2.65)
    delta_bar = 0.0
    for _ in range(120):
      delta_bar = g_bar.update(
        active=True, v_ego=27.8, e2e_curv=0.0, model_v2=md_left_close,
        lane_changing=False, camera_offset=0.0, center_gain=1.0, straight_deadzone=0.12,
        shyness_offset_m=-0.22,
      )
    self.assertGreater(delta_bar, 0.0)

  def test_phase4_fsd_telemetry_turzx_v3_badges_and_web_subgroups(self):
    # 1) FsdTelemetryLogger + summarize_telemetry
    with tempfile.TemporaryDirectory() as td:
      p = os.path.join(td, "fsd_lc_events.jsonl")
      lg = FsdTelemetryLogger(path=p, max_bytes=8192)
      self.assertTrue(lg.log_event("lc_start", action="overtake_left", side="left", v_kph=98.0, pass_through=True))
      self.assertTrue(lg.log_event("lc_complete", action="overtake_left", side="left", v_kph=105.0, duration_s=3.4))
      self.assertTrue(lg.log_event("lc_abort", action="overtake_return_right", side="right", v_kph=108.0, duration_s=0.8, reason="dynamic_bsd_threat", retry_count=1))
      self.assertTrue(lg.log_event("manual_return_handover", action="overtake_return_right", side="right", v_kph=108.0, reason="retry_exhausted", retry_count=3))
      rep = summarize_telemetry(p)
      self.assertEqual(rep["starts"], 1)
      self.assertEqual(rep["completions"], 1)
      self.assertEqual(rep["aborts"], 1)
      self.assertEqual(rep["right_return_aborts"], 1)
      self.assertEqual(rep["manual_handovers"], 1)
      self.assertAlmostEqual(rep["avg_duration_s"], 3.4, places=1)

    # 2) TURZX HUD renders v3 orange manual-return handover & new tactical badges in Dark & Light themes
    r = TurzxHudRenderer()
    for payload in (
      {"active": False, "mode": 2, "phase": "manual_return", "overtake_stage": "manual_return", "manual_return_alert": True, "hud_badge": "우측 직접 복귀"},
      {"active": True, "mode": 2, "phase": "lane_change", "action": "keep_right_return", "blinker_req": "right", "hud_badge": "1차로 양보 →"},
      {"active": True, "mode": 2, "phase": "lane_change", "action": "merge_yield_left", "blinker_req": "left", "hud_badge": "합류차 양보 ←"},
      {"active": False, "mode": 2, "phase": "waiting", "overtake_stage": "returning_backoff", "return_retry_count": 1, "return_retry_max": 2, "hud_badge": "우측 복귀 재시도 (1/2)"},
      {"active": True, "mode": 2, "phase": "waiting", "gap_seek_mode": "yield", "hud_badge": "갭 정렬 감속"},
    ):
      st = HudTelemetryState("KIA EV4")
      st.onroad = True
      st.enabled = True
      st.lat_active = True
      st.long_active = True
      st.v_kph = 104.0
      st.set_kph = 100.0
      st.gear = "D"
      st.lane_current = 1
      st.lane_count = 3
      st.apply_ev4_atc_status(payload)
      for theme in ("dark", "light"):
        im = r.render(st, {"page": 1, "theme": theme})
        self.assertEqual(im.size, (1920, 462))

    # 3) Verify NTUNE_SCHEMA (served dynamically by ntune_web.py -> web_static/js/app.js) exposes all v2 + v3 keys
    from openpilot.selfdrive.controls.ntune import GroupType, NTUNE_SCHEMA
    common_keys = {item["key"] for item in NTUNE_SCHEMA[GroupType.COMMON]}
    for key in (
      "autoOvertakeProfile", "autoOvertakeBoostKph", "autoOvertakeGapSeek",
      "autoKeepRightEnabled", "autoPreferLane2", "autoMergeYieldEnabled", "autoOvertakeReturnRetryMax",
      "ev4BusLaneBlock", "ev4KoreaLawGuard", "autoLaneChangeOneTouchHold",
      "manualLowSpeedTurn", "fsdLcEntryAssist", "fsdAdjacentShyness",
    ):
      self.assertIn(key, common_keys, f"missing {key} in NTUNE_SCHEMA[common]")


if __name__ == "__main__":
  unittest.main()
