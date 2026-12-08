from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.longitudinal_planner import OpenRoadCruiseGuard
from openpilot.selfdrive.controls.neokii.drive_summary import DriveSessionAccumulator, DriveSummaryCollector
from openpilot.selfdrive.controls.neokii.navi_controller import (
  NAVI_ACTIVE_EXTERNAL_HDA,
  NAVI_ACTIVE_EXTERNAL_NDA,
  NaviServer,
  extract_road_limit_dict,
)
from openpilot.system.hardware.hardwared import CanSilentIgnitionGuard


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

