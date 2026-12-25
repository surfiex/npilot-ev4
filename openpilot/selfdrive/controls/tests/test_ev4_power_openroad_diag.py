from types import SimpleNamespace

from openpilot.selfdrive.controls.controlsd import MadDecelAssistGuard
from openpilot.selfdrive.controls.lib.longitudinal_planner import (
  LongitudinalPlanner,
  OpenRoadCruiseGuard,
  get_cruise_accel,
)
from openpilot.selfdrive.controls.neokii.drive_summary import DriveSessionAccumulator, DriveSummaryCollector
from openpilot.selfdrive.controls.neokii.navi_controller import (
  NAVI_ACTIVE_EXTERNAL_HDA,
  NAVI_ACTIVE_EXTERNAL_NDA,
  NaviServer,
  extract_road_limit_dict,
)
from openpilot.selfdrive.selfdrived.selfdrived import AVG_FREQ_IGNORED_SERVICES, _collect_comm_issue_logs
from openpilot.system.hardware.hardwared import (
  CanSilentIgnitionGuard,
  DeviceStateCadence,
  ObdParkPauseGate,
  _has_valid_obd_park_pause_lease,
  _is_gear_park,
  _panda_logical_bus01_rx_totals,
)


def _lead(present=False, d_rel=100.0):
  return SimpleNamespace(present=present, dRel=d_rel)


class TestCanSilentIgnitionGuard:
  def test_ev4_parked_and_charging_goes_offroad_after_45s_bus01_silence(self):
    g = CanSilentIgnitionGuard(silent_offroad_s=45.0, wake_min_delta=50, wake_confirm_ticks=2)
    # Driving: bus 0+1 active
    rx = 1000
    for i in range(10):
      rx += 500
      assert g.update(now=float(i) * 0.5, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=rx, started=True, can_valid=True, v_ego=15.0) is True
    assert not g.suppressed

    # Car turns off: bus 0+1 stops advancing, canValid becomes False, v_ego=0
    t_park = 5.0
    for step in range(88):  # 44.0s -> still onroad
      t = t_park + step * 0.5
      assert g.update(now=t, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=rx, started=True, can_valid=False, v_ego=0.0) is True
    assert not g.suppressed

    # At >= 45s silence -> suppresses ghost ignition
    assert g.update(now=t_park + 46.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx, started=True, can_valid=False, v_ego=0.0) is False
    assert g.suppressed

    # Offroad (started=False, can_valid=None): stays suppressed on stray tiny wake frames
    rx += 5
    assert g.update(now=t_park + 50.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx, started=False, can_valid=None, v_ego=0.0) is False
    assert g.suppressed

    # Driver starts EV4 -> strong CAN traffic resumes (2 consecutive ticks >= 50 frames)
    rx += 400
    assert g.update(now=t_park + 51.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx, started=False, can_valid=None, v_ego=0.0) is False
    rx += 400
    assert g.update(now=t_park + 51.5, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx, started=False, can_valid=None, v_ego=0.0) is True
    assert not g.suppressed

  def test_never_suppresses_while_driving_or_bench_or_ignition_can(self):
    g = CanSilentIgnitionGuard(silent_offroad_s=45.0)
    # Bench (in_car=False): never suppresses
    assert g.update(now=0.0, raw_ignition=True, ignition_can=False, in_car=False,
                    bus01_rx_total=0, started=True, can_valid=False, v_ego=0.0) is True
    assert g.update(now=120.0, raw_ignition=True, ignition_can=False, in_car=False,
                    bus01_rx_total=0, started=True, can_valid=False, v_ego=0.0) is True
    assert not g.suppressed

    # Moving car (v_ego=5.0) with canValid=True: never suppresses even if counter stuck
    g2 = CanSilentIgnitionGuard(silent_offroad_s=45.0)
    g2.update(now=0.0, raw_ignition=True, ignition_can=False, in_car=True,
              bus01_rx_total=100, started=True, can_valid=True, v_ego=5.0)
    assert g2.update(now=60.0, raw_ignition=True, ignition_can=False, in_car=True,
                     bus01_rx_total=100, started=True, can_valid=True, v_ego=5.0) is True
    assert not g2.suppressed

    # ignitionCan=True always wins
    assert g2.update(now=120.0, raw_ignition=True, ignition_can=True, in_car=True,
                     bus01_rx_total=100, started=True, can_valid=False, v_ego=0.0) is True
    assert not g2.suppressed

  def test_fresh_boot_while_parked_and_charging_suppresses_after_45s(self):
    g = CanSilentIgnitionGuard(silent_offroad_s=45.0)
    assert g.update(now=0.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=0, started=True, can_valid=False, v_ego=0.0) is True
    assert g.update(now=46.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=0, started=True, can_valid=False, v_ego=0.0) is False
    assert g.suppressed

  def test_cold_iccu_charging_bus0_active_bus1_dead_suppresses_after_15s(self):
    g = CanSilentIgnitionGuard(silent_offroad_s=45.0, cold_iccu_offroad_s=15.0)
    rx = 100
    assert g.update(now=0.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx, bus1_rx_total=0, started=True, can_valid=False, v_ego=0.0) is True
    # Active Bus 0 frames with zero Bus 1 traffic -> still onroad at 14s
    rx += 500
    assert g.update(now=14.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx, bus1_rx_total=0, started=True, can_valid=False, v_ego=0.0) is True
    assert not g.suppressed
    # At 15.5s -> suppresses ghost onroad cleanly
    rx += 500
    assert g.update(now=15.5, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx, bus1_rx_total=0, started=True, can_valid=False, v_ego=0.0) is False
    assert g.suppressed


class TestOpenRoadCruiseGuard:
  def _call(self, g, **overrides):
    kw = dict(
      enabled=True,
      reset=False,
      v_cruise_initialized=True,
      force_decel=False,
      v_ego=21.0,             # 75.6 kph
      v_cruise=27.8,          # 100 kph
      lead_one=_lead(False),
      lead_two=_lead(False),
      a_target_mpc=1.5,
      should_stop_mpc=False,
      a_target_e2e=0.02,      # E2E conservative cap
      should_stop_e2e=False,
      a_cruise=0.8,
      cruise_should_stop=False,
      curve_offset=0.0,
      desired_curvature=0.0002,
      plan_ahead=-0.5,
      dt=0.05,
    )
    kw.update(overrides)
    return g.update(**kw)

  def test_ramps_smoothly_on_clear_highway_speed_cap(self):
    g = OpenRoadCruiseGuard()
    alphas = [self._call(g) for _ in range(25)]
    # 5 confirmation frames stay 0.0, 6th starts smooth ramp up to 1.0
    assert all(a == 0.0 for a in alphas[:5])
    assert 0.0 < alphas[5] < 0.2
    assert alphas[-1] == 1.0

  def test_immediately_yields_on_e2e_braking_or_red_light_plan(self):
    g = OpenRoadCruiseGuard()
    for _ in range(25):
      self._call(g)
    assert g.alpha == 1.0
    # E2E starts braking (-0.25) -> instant release
    assert self._call(g, a_target_e2e=-0.25) == 0.0
    assert not g.active

    # Re-engage, then test 10s E2E plan predicting intersection slowdown (-3.5 m/s)
    for _ in range(25):
      self._call(g)
    assert g.alpha == 1.0
    assert self._call(g, plan_ahead=-3.5) == 0.0
    assert not g.active

  def test_blocked_by_city_speed_curve_lead_and_decel_assist(self):
    g = OpenRoadCruiseGuard()
    # Low speed (< 50 kph)
    for _ in range(10):
      assert self._call(g, v_ego=12.0, v_cruise=16.7) == 0.0
    # Sharp curve
    for _ in range(10):
      assert self._call(g, desired_curvature=0.004) == 0.0
    # CurveSpeed active
    for _ in range(10):
      assert self._call(g, curve_offset=-0.12) == 0.0
    # Close leadOne or leadTwo
    for _ in range(10):
      assert self._call(g, lead_one=_lead(True, 45.0)) == 0.0
    for _ in range(10):
      assert self._call(g, lead_two=_lead(True, 50.0)) == 0.0
    # madDecelAssist (v_cruise_initialized=False)
    for _ in range(10):
      assert self._call(g, v_cruise_initialized=False) == 0.0
    # Disabled toggle
    for _ in range(10):
      assert self._call(g, enabled=False) == 0.0


class TestDriveSummaryFixes:
  def test_non_fault_events_lpf_jerk_12v_and_can_sleep_skip(self):
    sess = DriveSessionAccumulator(started_ts=1_700_000_000.0, car="Kia EV4 2025", git_commit="test")
    cs_ok = SimpleNamespace(
      vEgo=20.0, aEgo=0.0, canValid=True,
      steeringAngleDeg=0.0, steeringRateDeg=0.0, steeringTorque=0.0,
      steeringPressed=False, brakePressed=False, gasPressed=False,
      standstill=False, brakeHoldActive=False, steerFaultTemporary=False, steerFaultPermanent=False,
      cruiseState=SimpleNamespace(leadDistanceBars=2),
      exState=SimpleNamespace(autoHold=0, navSpeedLimit=100, slowingDownAlert=False, cruiseMaxSpeed=100.0, applyMaxSpeed=100.0),
    )
    cc_on = SimpleNamespace(enabled=True, latActive=True, longActive=True, actuators=SimpleNamespace(accel=0.0))
    ev_normal = [
      SimpleNamespace(name="laneChange", warning=True),
      SimpleNamespace(name="preLaneChangeRight", warning=True),
      SimpleNamespace(name="wrongGear", noEntry=True),
      SimpleNamespace(name="reverseGear", noEntry=True),
    ]
    periph = SimpleNamespace(voltage=12450.0)

    # Simulate 20 frames of +/-0.05 m/s^2 CAN quantization noise at 10Hz
    for i in range(20):
      cs_ok.aEgo = 0.05 if (i % 2 == 0) else -0.05
      sess.feed(0.1, car_state=cs_ok, car_control=cc_on,
                onroad_events=(ev_normal if i == 0 else []),
                peripheral_state=periph)

    assert sess.fault_count == 0
    assert sess.jerk_spike_count == 0
    assert sess.batt_aux_12v_min == 12.45

    # Real fault IS counted
    sess.feed(0.1, car_state=cs_ok, car_control=cc_on,
              onroad_events=[SimpleNamespace(name="canError", warning=True)])
    assert sess.fault_count == 1

    # Parked CAN-sleep frames (canValid=False, vEgo=0, enabled=False) are skipped (no duration/lead inflation)
    dur_before = sess.duration_s
    cs_sleep = SimpleNamespace(vEgo=0.0, aEgo=0.0, canValid=False)
    cc_off = SimpleNamespace(enabled=False, latActive=False, longActive=False)
    for _ in range(50):
      sess.feed(0.1, car_state=cs_sleep, car_control=cc_off,
                radar_state=SimpleNamespace(leadOne=SimpleNamespace(present=True, radar=False, dRel=2.0)),
                peripheral_state=SimpleNamespace(voltage=11900.0))
    assert sess.duration_s == dur_before
    assert sess.lead_present_s == 0.0
    assert sess.batt_aux_12v_min == 11.9

  def test_clock_sync_rename_updates_id_to_match_filename(self, tmp_path):
    collector = DriveSummaryCollector(conf_path=str(tmp_path))
    sess = DriveSessionAccumulator(started_ts=1_600_000_000.0, car="Kia EV4 2025", git_commit="test")
    sess.duration_s = 120.0
    collector.attach_session_for_test(sess)
    res = collector._flush_session(clear=True, min_duration_s=15.0)
    assert res is not None
    name, payload = res
    assert payload["filename"] == name
    assert payload["id"] == name.removesuffix(".json")


class TestNaviControllerCompatibilityAndDiag:
  def test_camelcase_aliases_and_nonstandard_active_and_raw_preview(self):
    pkt = {
      "active": 4,
      "roadLimit": {
        "roadLimitSpeed": 80,
        "camLimitSpeed": 60,
        "camLimitSpeedLeftDist": 320,
        "camType": 1,
        "currentRoadName": "테헤란로",
        "isNda2": True,
      },
    }
    rl = extract_road_limit_dict(pkt)
    assert rl is not None
    assert rl["road_limit_speed"] == 80
    assert rl["cam_limit_speed"] == 60
    assert rl["current_road_name"] == "테헤란로"

    # Exercise NaviServer._ingest_nda_json without launching sockets/threads
    srv = NaviServer.__new__(NaviServer)
    import threading
    srv.lock = threading.Lock()
    srv.remote_addr = None
    srv.remote_gps_addr = None
    srv.active = 0
    srv.json_road_limit = None
    srv.json_traffic_signal = None
    srv.last_updated = 0.0
    srv.last_updated_active = 0.0
    srv.last_valid_data_mono = 0.0
    srv.rx_packets = 0
    srv.nda_empty_packets = 0
    srv.last_rx_mono = 0.0
    srv.last_remote_ip = ""
    srv.last_error_msg = ""
    srv.last_raw_keys = []
    srv.last_raw_preview = ""
    srv.last_raw_active = None

    assert srv._ingest_nda_json(pkt, ("192.168.77.1", 50000)) is True
    assert srv.active == NAVI_ACTIVE_EXTERNAL_NDA
    assert srv.last_raw_active == 4
    assert srv.rx_packets == 1
    assert srv.nda_empty_packets == 0
    assert "roadLimit" in srv.last_raw_keys
    assert "테헤란로" in srv.last_raw_preview

    # Active=2 preserves HDA code
    assert srv._ingest_nda_json({"active": 2, "road_limit": {"road_limit_speed": 100}}, ("192.168.77.1", 50000)) is True
    assert srv.active == NAVI_ACTIVE_EXTERNAL_HDA

    # Empty NDA packet increments nda_empty_packets for live Naver Map debugging
    assert srv._ingest_nda_json({"active": 1, "road_limit": {"road_limit_speed": 0, "cam_type": 0}}, ("192.168.77.1", 50000)) is True
    assert srv.nda_empty_packets == 1


class TestLongMpcStopDistanceFallback:
  def test_process_lead_uses_ntune_stop_distance_for_radar_fallback(self):
    import numpy as np
    from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
    mpc = LongitudinalMpc.__new__(LongitudinalMpc)
    mpc.x0 = np.array([0.0, 15.0, 0.0])  # v_ego = 15 m/s (54 kph)
    # Radar says lead braking hard (-3.0), model is optimistic (+0.5); x_obs_radar sits inside [d_lo, d_hi]
    radar_lead = SimpleNamespace(present=True, dRel=30.0, vLead=10.0, aLeadK=-3.0, aLeadTau=1.5, modelProb=0.9)
    model_lead = SimpleNamespace(a=[0.5, 0.5, 0.5, 0.5, 0.5, 0.5])
    xv_short = mpc.process_lead(model_lead, radar_lead, stop_distance=4.0)
    xv_ev4 = mpc.process_lead(model_lead, radar_lead, stop_distance=5.6)
    # Larger stop_distance triggers earlier/stronger fallback to more pessimistic radar trajectory
    assert xv_ev4[-1, 0] < xv_short[-1, 0]


class TestCruiseAntiSurgingAndMadDecel:
  def test_can_silent_guard_suppresses_ev4_charging_bus0_active_bus1_silent_and_wakes_on_bus1(self):
    g = CanSilentIgnitionGuard(silent_offroad_s=45.0, invalid_offroad_s=90.0, cold_iccu_offroad_s=90.0,
                               wake_min_delta=50, wake_confirm_ticks=2)
    rx01 = 1000
    rx1 = 0
    # EV4 charging: bus 0 streams ~1000 fps (500/tick), bus 1 stays 0, canValid=False
    for i in range(180):  # 0..89.5s
      rx01 += 500
      assert g.update(now=i * 0.5, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=rx01, bus1_rx_total=rx1, started=True, can_valid=False, v_ego=0.0) is True
    assert not g.suppressed

    # At >= 90s of continuous canValid=False with bus 1 silent -> goes offroad
    rx01 += 500
    assert g.update(now=90.5, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx01, bus1_rx_total=rx1, started=True, can_valid=False, v_ego=0.0) is False
    assert g.suppressed

    # Continued charging traffic on bus 0 only must NOT cause false wake
    for i in range(10):
      rx01 += 500
      assert g.update(now=91.0 + i * 0.5, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=rx01, bus1_rx_total=rx1, started=False, can_valid=None, v_ego=0.0) is False
    assert g.suppressed

    # Driver starts EV4 -> ADAS bus 1 explodes to ~1955 fps -> wakes within 2 ticks (1.0s)
    rx01 += 1200
    rx1 += 950
    assert g.update(now=100.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx01, bus1_rx_total=rx1, started=False, can_valid=None, v_ego=0.0) is False
    rx01 += 1200
    rx1 += 950
    assert g.update(now=100.5, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx01, bus1_rx_total=rx1, started=False, can_valid=None, v_ego=0.0) is True
    assert not g.suppressed

  def test_open_road_guard_ramps_down_smoothly_on_non_safety_exit(self):
    g = OpenRoadCruiseGuard()
    kw = dict(
      enabled=True, reset=False, v_cruise_initialized=True, force_decel=False,
      v_ego=21.0, v_cruise=27.8, lead_one=_lead(False), lead_two=_lead(False),
      a_target_mpc=1.5, should_stop_mpc=False, a_target_e2e=0.10, should_stop_e2e=False,
      a_cruise=0.60, cruise_should_stop=False, curve_offset=0.0, desired_curvature=0.0002,
      plan_ahead=-0.5, dt=0.05,
    )
    for _ in range(25):
      g.update(**kw)
    assert g.alpha == 1.0

    # Non-safety exit (mild curve exceeding release threshold, no E2E braking): smooth ramp-down, NOT instant 0.0
    a1 = g.update(**{**kw, "desired_curvature": 0.0040})
    a2 = g.update(**{**kw, "desired_curvature": 0.0040})
    assert 0.85 < a1 < 1.0
    assert 0.75 < a2 < a1
    for _ in range(20):
      a_end = g.update(**{**kw, "desired_curvature": 0.0040})
    assert a_end == 0.0
    assert not g.active

  def test_get_cruise_accel_respects_car_a_max_and_stays_damped(self):
    # At 85 km/h on EV4, car a_max is ~0.42 m/s^2; must never spike to +2.0
    a_c = 0.0
    for _ in range(40):
      a_c = get_cruise_accel(v_cruise=110.0 / 3.6, v_ego=85.0 / 3.6,
                             a_cruise_prev=a_c, a_target_prev=a_c, dt=0.05, a_max=0.42)
      assert a_c <= 0.42 + 1e-9
    assert abs(a_c - 0.42) < 0.05

    # Simulate steady-state 95.3 km/h cruise with 0.35s plant lag and no vCluRatio quantization: zero hunting
    v_cruise = 95.3 / 3.6
    v_ego = 95.0 / 3.6
    v_des = v_ego
    a_c = 0.0
    a_hist = [0.0] * 7  # 0.35s delay at 20Hz
    sign_reversals = 0
    last_sign = 0
    for _ in range(200):  # 10s
      v_des = v_des + (0.05 / (2.0 + 0.05)) * (v_ego - v_des)
      a_prev = a_c
      a_c = get_cruise_accel(v_cruise, v_des, a_c, a_c, dt=0.05, a_max=0.35)
      v_des += 0.05 * (a_c + a_prev) / 2.0
      a_plant = a_hist.pop(0)
      a_hist.append(a_c)
      v_ego += 0.05 * a_plant
      sg = 1 if a_c > 0.05 else (-1 if a_c < -0.05 else 0)
      if sg != 0:
        if last_sign != 0 and sg != last_sign:
          sign_reversals += 1
        last_sign = sg
    assert sign_reversals == 0
    assert abs(v_ego - v_cruise) < 0.05

  def test_mad_decel_assist_blocks_cruise_echo_and_open_road_regen_coasting(self):
    g = MadDecelAssistGuard(confirm_frames=25)
    # 1. Cruise reset aEgo echo (-0.57, src='cruise', no lead) must NEVER trigger
    for _ in range(40):
      active, lead_stop = g.update(eligible=True, v_ego=20.0, plan_a_target=-0.57,
                                   plan_should_stop=False, plan_source='cruise', lead_one=_lead(False))
      assert not active
      assert not lead_stop

    # 2. Mild open-road E2E coasting (-0.45, no lead) must NOT trigger SCC chatter
    for _ in range(40):
      active, _ = g.update(eligible=True, v_ego=20.0, plan_a_target=-0.45,
                           plan_should_stop=False, plan_source='e2e', lead_one=_lead(False))
      assert not active

    # 3. Genuine close lead braking (-0.60, lead at 35m) DOES engage after 25 frames and releases cleanly
    for i in range(25):
      active, _ = g.update(eligible=True, v_ego=18.0, plan_a_target=-0.60,
                           plan_should_stop=False, plan_source='lead0', lead_one=_lead(True, 35.0))
      assert active == (i == 24)
    # Releases when braking demand eases above -0.15
    active, _ = g.update(eligible=True, v_ego=15.0, plan_a_target=-0.10,
                         plan_should_stop=False, plan_source='lead0', lead_one=_lead(True, 35.0))
    assert not active

    # 4. Strong open-road E2E emergency/red-light braking (-0.90) engages smoothly
    for i in range(25):
      active, _ = g.update(eligible=True, v_ego=15.0, plan_a_target=-0.90,
                           plan_should_stop=False, plan_source='e2e', lead_one=_lead(False))
      assert active == (i == 24)

    # 5. Distant lead (>15m) at standstill must NOT lock plan_lead_stop forever
    active, lead_stop = g.update(eligible=True, v_ego=0.0, plan_a_target=-0.05,
                                 plan_should_stop=True, plan_source='e2e', lead_one=_lead(True, 40.0))
    assert not lead_stop
    assert not active

  def test_mad_decel_assist_completes_stop_behind_stopped_lead_without_early_release(self):
    g = MadDecelAssistGuard(confirm_frames=25)
    stopped_lead = SimpleNamespace(present=True, dRel=6.5, vLead=0.0)
    # 1. Engage during approach (v=2.8 m/s, d=6.5m, a=-1.2) — fast 8-frame confirmation for urgent close stopped lead
    for i in range(8):
      active, _ = g.update(eligible=True, v_ego=2.8, plan_a_target=-1.2,
                           plan_should_stop=False, plan_source='e2e', lead_one=stopped_lead)
      assert active == (i == 7)
    # 2. As car slows to 1.0 m/s -> 0.55 m/s and planner eases braking to -0.08 (above -0.15 exit!),
    #    MadDecelAssistGuard MUST stay active and enter plan_lead_stop below 0.85 m/s!
    active, lead_stop = g.update(eligible=True, v_ego=1.0, plan_a_target=-0.08,
                                 plan_should_stop=False, plan_source='lead0', lead_one=SimpleNamespace(present=True, dRel=5.2, vLead=0.0))
    assert active
    assert not lead_stop
    active, lead_stop = g.update(eligible=True, v_ego=0.55, plan_a_target=-0.05,
                                 plan_should_stop=False, plan_source='lead0', lead_one=SimpleNamespace(present=True, dRel=4.8, vLead=0.0))
    assert active
    assert lead_stop
    # Holds cleanly at v=0.0 m/s while lead remains stopped
    active, lead_stop = g.update(eligible=True, v_ego=0.0, plan_a_target=-0.02,
                                 plan_should_stop=True, plan_source='lead0', lead_one=SimpleNamespace(present=True, dRel=4.6, vLead=0.0))
    assert active
    assert lead_stop
    # Releases immediately when lead departs (vLead=2.0, plan_a_target=+0.20)
    active, lead_stop = g.update(eligible=True, v_ego=0.0, plan_a_target=0.20,
                                 plan_should_stop=False, plan_source='lead0', lead_one=SimpleNamespace(present=True, dRel=6.5, vLead=2.0))
    assert not active
    assert not lead_stop

    # 3. Low-speed entry in previously dead 0.35..1.5 m/s band now engages cleanly behind stopped lead
    g2 = MadDecelAssistGuard(confirm_frames=25)
    for _ in range(8):
      active2, _ = g2.update(eligible=True, v_ego=1.0, plan_a_target=-0.95,
                             plan_should_stop=False, plan_source='lead0', lead_one=SimpleNamespace(present=True, dRel=5.5, vLead=0.0))
    assert active2

  def test_ev4_scc2_stop_req_at_0_65_and_approach_floor(self):
    from unittest.mock import patch
    from opendbc.can import CANPacker, CANParser
    from opendbc.car import structs
    from opendbc.car.hyundai import hyundaicanfd

    packer = CANPacker("hyundai_canfd_generated")
    CAN = SimpleNamespace(ECAN=0, ACAN=1, CAM=2)
    _, raw_rx, _ = packer.make_can_msg("SCC_CONTROL", 0, {"MainMode_ACC": 1, "ACCMode": 1})
    hud = SimpleNamespace(leadDistanceBars=2)

    def _run(v_ego, accel, stopping, standstill=False, scc_hold=False, a_last=-0.3):
      cs = SimpleNamespace(
        scc_control={"InfoDisplay": 0},
        scc_control_raw=raw_rx,
        canfd_scc_hold=scc_hold,
        is_metric=True,
        paddle_button=0,
        paddle_hold_frames=0,
        radar_state=None,
        model_v2=None,
        out=SimpleNamespace(
          vEgo=v_ego, vEgoCluster=v_ego, canValid=True,
          brakePressed=False, gasPressed=False, regenBraking=False,
          brakeHoldActive=False, parkingBrake=False, standstill=standstill,
          gearShifter=structs.CarState.GearShifter.drive,
          cruiseState=SimpleNamespace(available=True),
        ),
      )
      with patch.object(hyundaicanfd, "_stock_auto_regen_pass_enabled", return_value=True):
        msg, a_out = hyundaicanfd.create_acc_control_scc2(
          packer, CAN, True, a_last, accel, stopping, False, 50.0, hud, cs, decel_assist=False
        )
      cp = CANParser("hyundai_canfd_generated", [("SCC_CONTROL", 0)], bus=0)
      cp.update([(0, [(msg[0], msg[1], msg[2])])])
      return cp.vl["SCC_CONTROL"], a_out

    # Moving at 0.55 m/s (~2 km/h) with stopping=True and weak accel=-0.20 -> StopReq=1 AND firm approach floor <= -0.60
    sc, _ = _run(v_ego=0.55, accel=-0.20, stopping=True, standstill=False)
    assert int(sc["StopReq"]) == 1
    assert float(sc["aReqRaw"]) <= -0.59
    # Once standstill is reached -> StopReq=1 and aReq zeroed cleanly for smooth hold
    sc_hold, a_hold = _run(v_ego=0.0, accel=-0.80, stopping=True, standstill=True)
    assert int(sc_hold["StopReq"]) == 1
    assert abs(float(sc_hold["aReqRaw"])) < 0.02
    assert abs(a_hold) < 0.02


class TestDeviceStateCadenceAndCommIssueLogs:
  def test_set_offroad_alert_if_changed_avoids_repeated_fsync_on_inactive_temp_drift(self):
    from unittest.mock import patch
    from openpilot.system.hardware import hardwared

    hardwared.prev_offroad_states.pop("Offroad_TemperatureTooHigh", None)
    calls = []
    with patch.object(hardwared, "set_offroad_alert", side_effect=lambda *a: calls.append(a)):
      hardwared.set_offroad_alert_if_changed("Offroad_TemperatureTooHigh", False, "71.1C")
      hardwared.set_offroad_alert_if_changed("Offroad_TemperatureTooHigh", False, "71.2C")
      hardwared.set_offroad_alert_if_changed("Offroad_TemperatureTooHigh", False, "71.3C")
      assert len(calls) == 1
      # When show_alert transitions to True, it writes immediately and updates when temp changes
      hardwared.set_offroad_alert_if_changed("Offroad_TemperatureTooHigh", True, "95.0C")
      hardwared.set_offroad_alert_if_changed("Offroad_TemperatureTooHigh", True, "96.0C")
      assert len(calls) == 3

  def test_error_log_filters_normal_card_fingerprint_event(self, tmp_path, monkeypatch):
    import json
    from openpilot.common import npilot_error_log

    monkeypatch.setenv("NPILOT_ERROR_LOG_DIR", str(tmp_path))
    npilot_error_log._err_dedup_state.clear()
    fp_rec = json.dumps({
      "ctx": {"daemon": "card"}, "level": "ERROR", "filename": "car_helpers.py", "lineno": 175,
      "msg": {"event": "fingerprinted", "car_fingerprint": "KIA_EV4"},
    })
    real_rec = json.dumps({
      "ctx": {"daemon": "card"}, "level": "ERROR", "filename": "car_helpers.py", "lineno": 189,
      "msg": {"event": "car doesn't match any fingerprints"},
    })
    npilot_error_log.append_error_record(fp_rec)
    npilot_error_log.append_error_record(real_rec)
    logs = list(tmp_path.glob("error_*.log"))
    assert len(logs) == 1
    txt = logs[0].read_text(encoding="utf-8")
    assert "fingerprinted" not in txt
    assert "car doesn't match any fingerprints" in txt
  def test_device_state_cadence_holds_2hz_under_normal_and_timeout_panda_states(self):
    # Normal 10Hz pandaStates -> exact 0.5s intervals
    c = DeviceStateCadence(dt=0.5, early_tol_s=0.05)
    pub_t = []
    for frame in range(21):
      t = frame * 0.1
      if c.should_publish(t, frame % 5 == 0, ign_edge=False):
        pub_t.append(t)
    assert len(pub_t) == 5
    for a, b in zip(pub_t[:-1], pub_t[1:], strict=True):
      assert abs((b - a) - 0.5) < 1e-9

    # pandaStates timing out every 150ms -> stays near 2.0Hz instead of dropping to 1.33Hz
    c2 = DeviceStateCadence(dt=0.5, early_tol_s=0.05)
    pub_t2 = []
    for frame in range(40):
      t = frame * 0.15
      if c2.should_publish(t, frame % 5 == 0, ign_edge=False):
        pub_t2.append(t)
    dts = [b - a for a, b in zip(pub_t2[:-1], pub_t2[1:], strict=True)]
    avg_freq = 1.0 / (sum(dts) / len(dts))
    assert 1.8 <= avg_freq <= 2.2
    assert all(0.4 <= dt <= 0.65 for dt in dts)

    # ign_edge publishes immediately and resets next slot without back-to-back double fire
    c3 = DeviceStateCadence(dt=0.5, early_tol_s=0.05)
    assert c3.should_publish(0.0, True, ign_edge=False)
    assert c3.should_publish(0.2, False, ign_edge=True)
    assert not c3.should_publish(0.5, True, ign_edge=False)
    assert c3.should_publish(0.7, False, ign_edge=False)

    # Recovery after a long stall does not burst-fire
    c4 = DeviceStateCadence(dt=0.5, early_tol_s=0.05)
    assert c4.should_publish(0.0, True, ign_edge=False)
    assert c4.should_publish(2.0, False, ign_edge=False)
    assert not c4.should_publish(2.1, True, ign_edge=False)
    assert c4.should_publish(2.5, False, ign_edge=False)

  def test_comm_issue_logs_exclude_ignored_services_and_keep_real_faults(self):
    assert 'deviceState' in AVG_FREQ_IGNORED_SERVICES
    assert 'managerState' in AVG_FREQ_IGNORED_SERVICES

    sm = SimpleNamespace(
      valid={'alertDebug': False, 'lateralManeuverPlan': False, 'deviceState': True, 'radarState': False},
      alive={'alertDebug': False, 'lateralManeuverPlan': False, 'deviceState': False, 'managerState': True},
      freq_ok={'alertDebug': False, 'lateralManeuverPlan': False, 'deviceState': False, 'managerState': False, 'modelV2': False},
      ignore_valid=['alertDebug', 'lateralManeuverPlan'],
      ignore_alive=['alertDebug', 'lateralManeuverPlan'],
      _check_avg_freq=lambda s: s not in ('alertDebug', 'lateralManeuverPlan', 'deviceState', 'managerState'),
    )
    logs = _collect_comm_issue_logs(sm)
    assert logs == {
      'invalid': ['radarState'],
      'not_alive': ['deviceState'],
      'not_freq_ok': ['modelV2'],
    }


class TestCanHotPathAndRelayBurstFixes:
  def test_can_silent_guard_ignores_relay_open_burst_during_suppress_hold(self):
    g = CanSilentIgnitionGuard(silent_offroad_s=45.0, invalid_offroad_s=90.0, cold_iccu_offroad_s=90.0,
                               wake_min_delta=50, wake_confirm_ticks=2, suppress_hold_s=3.5)
    rx01 = 1000
    rx1 = 0
    for i in range(182):  # 0..90.5s charging (Bus 0 active, Bus 1 silent, canValid=False)
      rx01 += 500
      res = g.update(now=i * 0.5, raw_ignition=True, ignition_can=False, in_car=True,
                     bus01_rx_total=rx01, bus1_rx_total=rx1, started=True, can_valid=False, v_ego=0.0)
    assert res is False
    assert g.suppressed

    # Panda opens relay 0.3s after offroad -> transient Bus 1 burst for 3 ticks within 3.5s hold must NOT wake
    for dt in (0.3, 0.8, 1.3):
      rx01 += 600
      rx1 += 600
      assert g.update(now=90.5 + dt, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=rx01, bus1_rx_total=rx1, started=False, can_valid=None, v_ego=0.0) is False
      assert g.suppressed

    # Real restart after hold expires (at +4.0s and +4.5s) wakes cleanly in 2 ticks
    rx01 += 1000
    rx1 += 900
    assert g.update(now=94.5, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx01, bus1_rx_total=rx1, started=False, can_valid=None, v_ego=0.0) is False
    rx01 += 1000
    rx1 += 900
    assert g.update(now=95.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx01, bus1_rx_total=rx1, started=False, can_valid=None, v_ego=0.0) is True
    assert not g.suppressed

  def test_signal_get_raw_value_and_checksums_bit_exact(self):
    import random
    from opendbc.can.dbc import DBC
    from opendbc.car.crc import CRC16_XMODEM
    from opendbc.car.hyundai import spas
    from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum

    def ref_get_raw(sig, dat):
      ret = 0
      i = sig.msb // 8
      bits = sig.size
      while 0 <= i < len(dat) and bits > 0:
        lsb = sig.lsb if (sig.lsb // 8) == i else i * 8
        msb = sig.msb if (sig.msb // 8) == i else (i + 1) * 8 - 1
        size = msb - lsb + 1
        d = (dat[i] >> (lsb - (i * 8))) & ((1 << size) - 1)
        ret |= d << (bits - size)
        bits -= size
        i = i - 1 if sig.is_little_endian else i + 1
      return ret

    dbc = DBC("hyundai_canfd_generated")
    rng = random.Random(42)
    tested_sigs = 0
    for msg in dbc.addr_to_msg.values():
      full_dat = bytes(rng.getrandbits(8) for _ in range(max(msg.size, 8)))
      short_dat = full_dat[:max(1, msg.size // 2)]
      for sig in msg.sigs.values():
        assert sig.get_raw_value(full_dat) == ref_get_raw(sig, full_dat), f"mismatch on {msg.name}.{sig.name} (full)"
        assert sig.get_raw_value(short_dat) == ref_get_raw(sig, short_dat), f"mismatch on {msg.name}.{sig.name} (short)"
        tested_sigs += 1
    assert tested_sigs > 500

    # Verify hkg_can_fd_checksum and spas.checksum against reference implementation on bytes input
    ref_xor = {8: 0x5F29, 16: 0x041D, 24: 0x819D, 32: 0x9F5B}
    for size in (8, 16, 24, 32):
      addr = 0x165 if size == 24 else 0x16A if size == 32 else 0x10B
      raw = bytes(rng.getrandbits(8) for _ in range(size))
      crc_ref = 0x0000
      for b in raw[2:] + addr.to_bytes(2, "little"):
        crc_ref = ((crc_ref << 8) & 0xFFFF) ^ CRC16_XMODEM[(crc_ref >> 8) ^ b]
      crc_ref ^= ref_xor[size]
      assert hkg_can_fd_checksum(addr, None, raw) == crc_ref
      if size in (24, 32):
        assert spas.checksum(addr, raw) == crc_ref

  def test_can_parser_dirty_vl_all_and_update_seq(self):
    from opendbc.can import CANPacker, CANParser

    packer = CANPacker("hyundai_canfd_generated")
    cp = CANParser("hyundai_canfd_generated", [("WHEEL_SPEEDS", 50), ("STEERING_SENSORS", 50)], bus=0)
    assert cp._update_seq == 0
    assert cp.last_updated_addrs is None

    _, w1, _ = packer.make_can_msg("WHEEL_SPEEDS", 0, {"WHL_SpdFLVal": 36.0})
    _, w2, _ = packer.make_can_msg("WHEEL_SPEEDS", 0, {"WHL_SpdFLVal": 72.0})
    upd = cp.update([(1_000_000_000, [(0xA0, w1, 0), (0xA0, w2, 0)])])
    assert cp._update_seq == 1
    assert upd == {0xA0}
    assert cp.last_updated_addrs == {0xA0}
    assert len(cp.vl_all["WHEEL_SPEEDS"]["WHL_SpdFLVal"]) == 2
    assert abs(cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"] - 72.0) < 0.1
    assert cp.ts_nanos["WHEEL_SPEEDS"]["WHL_SpdFLVal"] == 1_000_000_000

    # Next tick with no 0xA0 clears vl_all for 0xA0 while keeping latest vl
    upd2 = cp.update([(1_010_000_000, [])])
    assert cp._update_seq == 2
    assert upd2 == set()
    assert cp.vl_all["WHEEL_SPEEDS"]["WHL_SpdFLVal"] == []
    assert abs(cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"] - 72.0) < 0.1

  def test_ev4_multi_radar_inplace_and_shm_cache_priming(self, tmp_path):
    from unittest.mock import patch
    from openpilot.selfdrive.controls.neokii import ev4_adas_navi as ean

    tr = ean.Ev4MultiRadarTracker()
    # Build valid front radar 0x3A5 frame: vcnt=25, d_rel=20.0m (400), y_rel=-1.5m (-30), v_rel=-2.5m/s (-250)
    raw_val = (400 << 63) | ((0x1000 - 30) << 76) | ((0x4000 - 250) << 88)
    buf = bytearray(raw_val.to_bytes(16, "little"))
    buf[5] = 25
    assert tr.feed_frame(1, 0x3A5, bytes(buf), now=10.0) is True
    rec1 = tr._tracks[0x3A5]
    assert abs(rec1[0] - 20.0) < 1e-6
    assert abs(rec1[1] - (-1.5)) < 1e-6
    assert abs(rec1[2] - (-2.5)) < 1e-6
    # Second frame mutates same track list in-place (zero list allocation)
    assert tr.feed_frame(1, 0x3A5, bytes(buf), now=10.05) is True
    assert tr._tracks[0x3A5] is rec1
    assert rec1[5] == 2

    # Valid corner radar 0x235 frame: qual=60, age=10, d_rel=15.0m (300), y_rel=+2.0m (2088), v_rel=-1.0m/s (1980)
    c_val = (60 << 24) | (10 << 32) | (300 << 64) | (2088 << 78) | (1980 << 91)
    assert tr.feed_frame(1, 0x235, c_val.to_bytes(16, "little"), now=10.05) is True
    crec = tr._tracks[0x235]
    assert abs(crec[0] - 15.0) < 1e-6
    assert abs(crec[1] - 2.0) < 1e-6
    assert abs(crec[2] - (-1.0)) < 1e-6

    # maybe_write_shm primes in-process cache so read_ev4_adas_navi_shm skips json.load
    mgr = ean.Ev4AdasNaviManager()
    mgr._dirty = True
    shm_path = str(tmp_path / "ev4_adas_navi.json")
    assert mgr.maybe_write_shm(now=100.0, min_interval=0.0, path=shm_path) is True
    with patch.object(ean.json, "load", side_effect=AssertionError("should hit in-process SHM cache")):
      cached = ean.read_ev4_adas_navi_shm(path=shm_path, max_age_s=60.0)
    assert isinstance(cached, dict) and "adasis" in cached

  def test_shm_writers_create_no_gc_cycles_when_gc_disabled(self, tmp_path):
    import gc
    from opendbc.car.hyundai import spas
    from openpilot.selfdrive.controls.neokii import ev4_adas_navi as ean
    from openpilot.selfdrive.controls.neokii.ev4_battery import Ev4BatteryDecoder

    mgr = ean.Ev4AdasNaviManager()
    batt = Ev4BatteryDecoder()
    batt.last_rx_mono = 10.0
    p1 = str(tmp_path / "adas.json")
    p2 = str(tmp_path / "batt.json")
    p3 = str(tmp_path / "spas.json")

    was_enabled = gc.isenabled()
    gc.collect()
    gc.disable()
    try:
      for i in range(25):
        mgr._dirty = True
        assert mgr.maybe_write_shm(now=100.0 + i, min_interval=0.0, path=p1) is True
        batt._dirty = True
        assert batt.maybe_write_shm(now=100.0 + i, min_interval=0.0, path=p2) is True
        assert spas.write_shm_json(p3, {"i": i, "ok": True}) is True
      leaked = gc.collect()
      assert leaked == 0, f"SHM JSON writers leaked {leaked} cyclic objects under gc.disable()"
    finally:
      if was_enabled:
        gc.enable()

  def test_create_lfahda_cluster_masks_stock_hod_popups_and_chime(self):
    from opendbc.can import CANPacker, CANParser
    from opendbc.car.hyundai import hyundaicanfd
    from opendbc.car.hyundai.values import HyundaiFlags

    packer = CANPacker("hyundai_canfd_generated")
    CAN = SimpleNamespace(ECAN=0, ACAN=1, CAM=2)
    # Reproduce real EV4 seg33/seg37 stock camera HOD timeout on 0x1E0 (HDA_InfoPUDis=6, HDA_LFA_WrnSnd=1)
    _, raw_1e0, _ = packer.make_can_msg("LFAHDA_CLUSTER", 2, {
      "HDA_OptUsmSta": 2,
      "HDA_CntrlModSta": 2,
      "HDA_LFA_SymSta": 3,
      "HDA_InfoPUDis": 6,
      "HDA_InfoPUDis1": 2,
      "HDA_LFA_WrnSnd": 1,
      "HDA_TDMRMDclReq": 1,
    })
    cs = SimpleNamespace(
      CP=SimpleNamespace(flags=HyundaiFlags.CANFD_CAMERA_SCC),
      lfahda_cluster={"HDA_LFA_SymSta": 3},
      lfahda_cluster_raw=raw_1e0,
    )
    msg = hyundaicanfd.create_lfahda_cluster(packer, CAN, True, CS=cs, lat_active=True)
    assert msg is not None
    cp = CANParser("hyundai_canfd_generated", [("LFAHDA_CLUSTER", 0)], bus=0)
    cp.update([(0, [msg])])
    vl = cp.vl["LFAHDA_CLUSTER"]
    assert int(vl["HDA_OptUsmSta"]) == 2
    assert int(vl["HDA_CntrlModSta"]) == 2
    assert int(vl["HDA_LFA_SymSta"]) == 2
    assert int(vl["HDA_InfoPUDis"]) == 0
    assert int(vl["HDA_InfoPUDis1"]) == 0
    assert int(vl["HDA_LFA_WrnSnd"]) == 0
    assert int(vl["HDA_TDMRMDclReq"]) == 0

  def test_ev4_lane_solid_vs_dashed_0x161_and_bus1_0x362(self):
    from openpilot.selfdrive.controls.neokii import ev4_adas_navi as ean

    assert 0x362 in ean.EV4_NAVI_BUS1_ADDRS
    # Real EV4 0x161 mapping: 8/10 = dashed, 2/4/6 = solid
    assert ean.CCNC_LANE_STYLE_MAP[8] == "dashed"
    assert ean.CCNC_LANE_STYLE_MAP[10] == "dashed"
    assert ean.CCNC_LANE_STYLE_MAP[2] == "solid_white"
    assert ean.CCNC_LANE_STYLE_MAP[6] == "solid_white"

    # Highway 2/2 rightmost lane: 0x161 has left=10 (green dashed), right=2 (white solid shoulder)
    lc = ean.Ev4LaneCamDecoder()
    lc.update_161_decoded(left_raw=10, right_raw=2, now=10.0)
    d = lc.to_dict(10.0)
    assert d["left_style"] == "dashed" and d["left_solid"] is False
    assert d["right_style"] == "solid_white" and d["right_solid"] is True

    # Bus 1 0x362 primary source adds exact yellow vs white solid distinction (left=solid yellow, right=dashed white)
    raw_362 = bytearray(16)
    raw_362[5] = 1 | (0 << 4)   # left type=1 (solid), right type=0 (dashed)
    raw_362[6] = 2 | (1 << 4)   # left color=2 (yellow), right color=1 (white)
    mgr = ean.Ev4AdasNaviManager()
    assert mgr.feed_frame(1, 0x362, bytes(raw_362), now=20.0) is True
    d2 = mgr.lane_cam.to_dict(20.0)
    assert d2["left_style"] == "solid_yellow" and d2["left_solid"] is True and d2["left_yellow"] is True
    assert d2["right_style"] == "dashed" and d2["right_solid"] is False

  def test_cold_silent_ghost_boot_suppresses_after_45s_and_never_false_triggers_on_normal_start(self):
    # Reproduces 2026-12-14 routes 00000010/12/13: parked wake with ignitionLine=True,
    # ignitionCan=False, 0 CAN frames (card never publishes carState -> can_valid=None).
    g = CanSilentIgnitionGuard(silent_offroad_s=45.0, wake_min_delta=50, wake_confirm_ticks=2, suppress_hold_s=3.5)
    # Sit offroad for 200s first (simulates normal parked sleep before ignition turns on)
    assert g.update(now=0.0, raw_ignition=False, ignition_can=False, in_car=True,
                    bus01_rx_total=0, started=False, can_valid=None, v_ego=0.0) is False
    assert g.update(now=200.0, raw_ignition=False, ignition_can=False, in_car=True,
                    bus01_rx_total=0, started=False, can_valid=None, v_ego=0.0) is False

    # Ignition goes high and manager transitions to started=True with can_valid=None:
    # must NOT false-suppress on tick 1 even though _last_rx_activity_ts was 200s ago.
    for step in range(90):  # 200.0 .. 244.5s (<45s)
      t = 200.0 + step * 0.5
      assert g.update(now=t, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=0, started=True, can_valid=None, v_ego=0.0) is True
    assert not g.suppressed

    # At >=45s of continuous zero-CAN cold-silent onroad -> suppresses to offroad
    assert g.update(now=245.5, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=0, started=True, can_valid=None, v_ego=0.0) is False
    assert g.suppressed

    # Stray tiny frames (<50) keep it offroad; real EV4 CAN resume after hold wakes within 1.0s (2 ticks)
    assert g.update(now=250.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=8, started=False, can_valid=None, v_ego=0.0) is False
    assert g.update(now=250.5, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=600, started=False, can_valid=None, v_ego=0.0) is False
    assert g.update(now=251.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=1200, started=False, can_valid=None, v_ego=0.0) is True
    assert not g.suppressed

  def test_ev4_multi_radar_rejects_adjacent_passby_and_catches_genuine_cutin(self):
    from openpilot.selfdrive.controls.neokii import ev4_adas_navi as ean

    def _pack_front(d_rel: float, y_rel: float, v_rel: float, vcnt: int = 200) -> bytes:
      d_raw = int(round(d_rel / 0.05)) & 0x1FFF
      y_raw = int(round(y_rel / 0.05)) & 0xFFF
      v_raw = int(round(v_rel / 0.01)) & 0x3FFF
      raw_val = (d_raw << 63) | (y_raw << 76) | (v_raw << 88)
      buf = bytearray(raw_val.to_bytes(16, "little"))
      buf[5] = vcnt
      return bytes(buf)

    # 1) Reproduce 2026-12-16 Trip 2 seg 16: overtaking right-lane car on gentle right curve (-3.5 deg)
    #    with sudden fender reflection walk at d=4.3m (y=-3.35 -> -2.60m -> -2.55m): must NEVER trigger cut-in!
    tr16 = ean.Ev4MultiRadarTracker()
    seg16_seq = [
      (0.00, 15.6, -3.80, -4.5), (0.20, 14.7, -3.60, -4.6), (0.40, 13.5, -3.60, -4.9),
      (0.60, 12.3, -3.50, -5.0), (0.80, 10.9, -3.60, -5.5), (1.00, 9.6, -3.60, -5.6),
      (1.20, 8.2, -3.55, -5.7), (1.40, 6.7, -3.35, -5.7), (1.60, 5.6, -3.15, -5.6),
      (1.80, 4.3, -2.60, -5.5), (2.00, 3.2, -2.55, -5.9), (2.20, 2.6, -2.30, -5.7),
      (2.40, 1.8, -2.25, -6.1),
    ]
    for dt_s, d_m, y_m, vr_ms in seg16_seq:
      tr16.feed_frame(1, 0x3A5, _pack_front(d_m, y_m, vr_ms), now=100.0 + dt_s)
      ev = tr16.evaluate(100.0 + dt_s, v_ego_ms=24.2, steer_deg=-3.5, yaw_rate_dps=-1.2,
                         left_blinker=False, right_blinker=False)
      assert ev["cutin"]["active"] is False, f"seg16 false cut-in at t={dt_s}, d={d_m}, y={y_m}: {ev['cutin']}"

    # 2) Reproduce 2026-12-16 Trip 2 seg 21: passing right-lane car at y=-4.3 -> -3.15m with stale peak_abs_y=10.25m
    tr21 = ean.Ev4MultiRadarTracker()
    tr21.feed_frame(1, 0x3A6, _pack_front(15.0, -4.4, -6.5), now=200.0)
    tr21._tracks[0x3A6][8] = 10.25  # simulate stale peak from earlier curve
    seg21_seq = [
      (0.20, 13.7, -4.40, -6.5), (0.40, 12.4, -4.35, -6.5), (0.60, 11.1, -4.30, -6.6),
      (0.80, 9.8, -4.25, -6.7), (1.00, 8.6, -4.10, -6.6), (1.20, 7.2, -3.85, -6.5),
      (1.40, 5.8, -3.55, -6.2), (1.50, 5.1, -3.30, -6.0), (1.60, 4.4, -3.25, -5.8),
      (1.75, 3.1, -3.15, -5.7),
    ]
    for dt_s, d_m, y_m, vr_ms in seg21_seq:
      tr21.feed_frame(1, 0x3A6, _pack_front(d_m, y_m, vr_ms), now=200.0 + dt_s)
      ev = tr21.evaluate(200.0 + dt_s, v_ego_ms=21.6, steer_deg=0.6, yaw_rate_dps=0.2,
                         left_blinker=False, right_blinker=False)
      assert ev["cutin"]["active"] is False, f"seg21 false cut-in at t={dt_s}, d={d_m}, y={y_m}: {ev['cutin']}"

    # 3) Genuine aggressive cut-in (d=16m -> 11m, y=-3.2m -> -1.5m at 1.1 m/s inward) MUST still trigger early & release cleanly!
    tr_ok = ean.Ev4MultiRadarTracker()
    triggered = False
    for step in range(18):
      t = 300.0 + step * 0.1
      d_m = 16.0 - step * 0.35
      y_m = -3.2 + step * 0.11
      tr_ok.feed_frame(1, 0x3A7, _pack_front(d_m, y_m, -3.5), now=t)
      ev = tr_ok.evaluate(t, v_ego_ms=23.6, steer_deg=0.0, yaw_rate_dps=0.0,
                          left_blinker=False, right_blinker=False)
      if ev["cutin"]["active"]:
        triggered = True
        assert abs(ev["cutin"]["y_lat_m"]) <= 2.30
        break
    assert triggered, "genuine aggressive cut-in failed to trigger anticipatory braking"
    # Once the latched track disappears, latch must clear immediately on next evaluate
    tr_ok._tracks.clear()
    ev_clr = tr_ok.evaluate(t + 0.05, v_ego_ms=23.6, steer_deg=0.0, yaw_rate_dps=0.0,
                            left_blinker=False, right_blinker=False)
    assert ev_clr["cutin"]["active"] is False

  def test_can_silent_guard_default_invalid_offroad_is_45s_for_post_shutdown_bus1_silence(self):
    g = CanSilentIgnitionGuard()
    assert g.invalid_offroad_s == 45.0
    assert g.cold_iccu_offroad_s == 15.0
    rx01 = 1000
    # With Bus 1 present and silent (cold ICCU charging wake), suppresses cleanly at 15.0s
    for i in range(30):  # 0..14.5s
      rx01 += 500
      assert g.update(now=i * 0.5, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=rx01, bus1_rx_total=0, started=True, can_valid=False, v_ego=0.0) is True
    assert not g.suppressed
    rx01 += 500
    assert g.update(now=15.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=rx01, bus1_rx_total=0, started=True, can_valid=False, v_ego=0.0) is False
    assert g.suppressed

    # Without bus1_rx_total telemetry, falls back to invalid_offroad_s == 45.0s
    g2 = CanSilentIgnitionGuard()
    rx02 = 1000
    for i in range(90):  # 0..44.5s
      rx02 += 500
      assert g2.update(now=i * 0.5, raw_ignition=True, ignition_can=False, in_car=True,
                       bus01_rx_total=rx02, bus1_rx_total=None, started=True, can_valid=False, v_ego=0.0) is True
    assert not g2.suppressed
    rx02 += 500
    assert g2.update(now=45.5, raw_ignition=True, ignition_can=False, in_car=True,
                     bus01_rx_total=rx02, bus1_rx_total=None, started=True, can_valid=False, v_ego=0.0) is False
    assert g2.suppressed

  def test_ev4_flipped_harness_iccu_charging_never_cycles_on_relay_close(self):
    from openpilot.cereal import log

    def _ps(flipped: bool, c0: int, c1: int, c2: int):
      return SimpleNamespace(
        harnessStatus=log.PandaState.HarnessStatus.flipped if flipped else log.PandaState.HarnessStatus.normal,
        canState0=SimpleNamespace(totalRxCnt=c0),
        canState1=SimpleNamespace(totalRxCnt=c1),
        canState2=SimpleNamespace(totalRxCnt=c2),
      )

    # Normal harness maps logical Bus 0 -> canState0; flipped (EV4) maps logical Bus 0 -> canState2
    assert _panda_logical_bus01_rx_totals([_ps(False, 1000, 200, 9999)]) == (1200, 200)
    assert _panda_logical_bus01_rx_totals([_ps(True, 1000, 200, 9999)]) == (10199, 200)

    # Reproduce 2026-12-19 00000061..000000aa (74x 48.5s ICCU charging loop on EV4 flipped harness):
    # Onroad (relay open): canState0 (camera) frozen, canState1 (ADAS) = 0, canState2 (Bus 0) = +530/0.5s
    # With CAN_COLD_ICCU_OFFROAD_S = 15.0 (commit 2d31f422e), suppresses cleanly at t >= 15.0s
    g = CanSilentIgnitionGuard()
    c0, c1, c2 = 1932, 0, 1868
    for step in range(31):  # 0.0 .. 15.0s
      t = step * 0.5
      c2 += 530
      bus01, bus1 = _panda_logical_bus01_rx_totals([_ps(True, c0, c1, c2)])
      ign = g.update(now=t, raw_ignition=True, ignition_can=False, in_car=True,
                     bus01_rx_total=bus01, bus1_rx_total=bus1, started=True, can_valid=False, v_ego=0.0)
      if t < 15.0:
        assert ign is True
      else:
        assert ign is False
    assert g.suppressed is True
    assert g._wake_requires_bus1 is True

    # Offroad (relay closed): Bus 0 shorts onto canState0 (+530/tick on BOTH c0 and c2!), c1 stays 0.
    # Previously this woke comma 4 after 3.5s -> 74x loop; now it must stay offroad indefinitely!
    for step in range(1, 240):  # 2 full minutes offroad during ICCU charging
      t = 15.0 + step * 0.5
      c0 += 530
      c2 += 530
      bus01, bus1 = _panda_logical_bus01_rx_totals([_ps(True, c0, c1, c2)])
      assert g.update(now=t, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=bus01, bus1_rx_total=bus1, started=False, can_valid=None, v_ego=0.0) is False
    assert g.suppressed is True

    # Driver starts EV4 (true IG-ON) -> ADAS Bus 1 (canState1) wakes at ~1900 fps -> wakes in 2 ticks (1.0s)!
    c0 += 1300
    c1 += 950
    c2 += 1300
    bus01, bus1 = _panda_logical_bus01_rx_totals([_ps(True, c0, c1, c2)])
    assert g.update(now=170.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=bus01, bus1_rx_total=bus1, started=False, can_valid=None, v_ego=0.0) is False
    c0 += 1300
    c1 += 950
    c2 += 1300
    bus01, bus1 = _panda_logical_bus01_rx_totals([_ps(True, c0, c1, c2)])
    assert g.update(now=170.5, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=bus01, bus1_rx_total=bus1, started=False, can_valid=None, v_ego=0.0) is True
    assert g.suppressed is False

  def test_ev4_post_drive_shutdown_suppresses_at_6s_and_ignores_late_iccu_bus0_wake(self):
    # Reproduces 2026-12-21 000000b3--45/46 (canError + 200k err0) & 000000b4 (late ICCU wake after silence)
    # and catches EV4 BMS (0x7E4) awake right after IG-OFF for offroad harness OBD-II snapshot.
    g = CanSilentIgnitionGuard()
    c0, c1, c2 = 1000, 1000, 1000
    # 1) Normal driving with active Bus 1 (~1900 fps)
    for step in range(10):
      c0 += 500
      c1 += 950
      c2 += 500
      assert g.update(now=step * 0.5, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=c2 + c1, bus1_rx_total=c1, started=True, can_valid=True, v_ego=12.0) is True
    assert g._saw_bus1_traffic is True

    # 2) Driver parks and turns car OFF: Bus 1 freezes, canValid becomes False, Bus 0 ICCU still ticking
    t_off = 5.0
    for step in range(12):  # 0..5.5s -> stays onroad
      c2 += 530
      assert g.update(now=t_off + step * 0.5, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=c2 + c1, bus1_rx_total=c1, started=True, can_valid=False, v_ego=0.0) is True
    assert not g.suppressed

    # At >= 6.0s post-drive Bus 1 silence + canValid=False -> suppresses promptly BEFORE BMS sleep & Bus 2 TX NAK storm!
    c2 += 530
    assert g.update(now=t_off + 6.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=c2 + c1, bus1_rx_total=c1, started=True, can_valid=False, v_ego=0.0) is False
    assert g.suppressed is True
    assert g._wake_requires_bus1 is True

    # 3) Car goes totally silent for 3 minutes, then ICCU 12V saver wakes ONLY Bus 0 (c1 stays frozen!) -> MUST NOT WAKE!
    for step in range(1, 20):
      assert g.update(now=t_off + 6.0 + step * 10.0, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=c2 + c1, bus1_rx_total=c1, started=False, can_valid=None, v_ego=0.0) is False
    for step in range(1, 20):
      c2 += 600
      assert g.update(now=t_off + 220.0 + step * 0.5, raw_ignition=True, ignition_can=False, in_car=True,
                      bus01_rx_total=c2 + c1, bus1_rx_total=c1, started=False, can_valid=None, v_ego=0.0) is False
    assert g.suppressed is True

    # 4) True IG-ON: Bus 1 wakes -> wakes back onroad in 2 ticks (1.0s)!
    c1 += 900
    c2 += 900
    assert g.update(now=t_off + 250.0, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=c2 + c1, bus1_rx_total=c1, started=False, can_valid=None, v_ego=0.0) is False
    c1 += 900
    c2 += 900
    assert g.update(now=t_off + 250.5, raw_ignition=True, ignition_can=False, in_car=True,
                    bus01_rx_total=c2 + c1, bus1_rx_total=c1, started=False, can_valid=None, v_ego=0.0) is True
    assert g.suppressed is False


class TestObdParkPauseGate:
  def test_park_pause_gate_safety_and_hold(self):
    g = ObdParkPauseGate()
    # No lease -> inactive
    assert not g.update(lease_active=False, started=True, cs_alive=True, gear_park=True, standstill=True, v_ego=0.0, engaged=False)
    # Reject entry when not in Park, moving, engaged, or carState stale
    assert not g.update(lease_active=True, started=True, cs_alive=True, gear_park=False, standstill=True, v_ego=0.0, engaged=False)
    assert not g.update(lease_active=True, started=True, cs_alive=True, gear_park=True, standstill=False, v_ego=0.0, engaged=False)
    assert not g.update(lease_active=True, started=True, cs_alive=True, gear_park=True, standstill=True, v_ego=0.5, engaged=False)
    assert not g.update(lease_active=True, started=True, cs_alive=True, gear_park=True, standstill=True, v_ego=0.0, engaged=True)
    assert not g.update(lease_active=True, started=True, cs_alive=False, gear_park=True, standstill=True, v_ego=0.0, engaged=False)
    assert not g.active

    # Valid Park + standstill + disengaged + alive -> enters temporary offroad
    assert g.update(lease_active=True, started=True, cs_alive=True, gear_park=True, standstill=True, v_ego=0.0, engaged=False)
    assert g.active

    # Holds offroad even after card stops (started=False, cs_alive=False) while lease stays valid
    assert g.update(lease_active=True, started=False, cs_alive=False, gear_park=False, standstill=False, v_ego=0.0, engaged=False)
    assert g.active

    # Lease expires/released -> immediately exits pause and resumes onroad
    assert not g.update(lease_active=False, started=False, cs_alive=False, gear_park=False, standstill=False, v_ego=0.0, engaged=False)
    assert not g.active

    # Already offroad with valid lease -> holds offroad cleanly until lease released
    assert g.update(lease_active=True, started=False, cs_alive=False, gear_park=False, standstill=False, v_ego=0.0, engaged=False)
    assert g.active
    assert not g.update(lease_active=False, started=False, cs_alive=False, gear_park=False, standstill=False, v_ego=0.0, engaged=False)

  def test_obd_park_pause_lease_ttl_validation(self):
    import os
    import tempfile

    with tempfile.TemporaryDirectory() as td:
      lp = os.path.join(td, "park_pause_lease")
      assert not _has_valid_obd_park_pause_lease(lp, now_boot_s=100.0)
      with open(lp, "w", encoding="utf-8") as fp:
        fp.write("115.0\n")
      assert _has_valid_obd_park_pause_lease(lp, now_boot_s=100.0)
      # Expired
      assert not _has_valid_obd_park_pause_lease(lp, now_boot_s=115.0)
      # Excessive TTL (> 30s) rejected fail-safe
      with open(lp, "w", encoding="utf-8") as fp:
        fp.write("200.0\n")
      assert not _has_valid_obd_park_pause_lease(lp, now_boot_s=100.0)
      # Corrupt content rejected
      with open(lp, "w", encoding="utf-8") as fp:
        fp.write("not-a-float\n")
      assert not _has_valid_obd_park_pause_lease(lp, now_boot_s=100.0)

  def test_is_gear_park_with_real_cereal_carstate(self):
    from opendbc.car import structs
    from openpilot.cereal import messaging

    m_park = messaging.new_message("carState")
    m_park.carState.gearShifter = structs.CarState.GearShifter.park
    assert _is_gear_park(m_park.carState.gearShifter) is True

    m_drive = messaging.new_message("carState")
    m_drive.carState.gearShifter = structs.CarState.GearShifter.drive
    assert _is_gear_park(m_drive.carState.gearShifter) is False

    assert _is_gear_park("park") is True
    assert _is_gear_park("drive") is False
    assert _is_gear_park(None) is False







