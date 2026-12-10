import json
from types import SimpleNamespace
import numpy as np
import pytest

from openpilot.selfdrive.controls.neokii.cits_traffic_light import (
  CITS_BASE_STOP_LINE_MARGIN_M,
  CitsTrafficLightController,
)


def _make_navi(*, dist=60, red=True, green=False, left=False, red_s=15, green_s=0, left_s=0, highway=False):
  ts = SimpleNamespace(
    distance=dist,
    isRedLightOn=red,
    isGreenLightOn=green,
    isLeftLightOn=left,
    redLightRemainTime=red_s,
    greenLightRemainTime=green_s,
    leftLightRemainTime=left_s,
  )
  return SimpleNamespace(isHighway=highway, ts=ts)


class TestCitsTrafficLight:
  def test_red_light_20hz_countdown_stop_hold_and_green_release(self):
    ctrl = CitsTrafficLightController()
    t = 100.0
    navi_red = _make_navi(dist=60, red=True, green=False, red_s=20)

    # Frame 1: debounce (confirm_frames == 1 -> not active yet)
    obs, fstop = ctrl.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=12.0, standstill=False,
      gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
      navi_data=navi_red, navi_updated=True, dt=0.05, now=t,
    )
    assert obs is None and fstop is False

    # Frame 2 (20 Hz tick without new 3 Hz packet): confirms active & counts down by v*dt (0.6m)
    t += 0.05
    obs, fstop = ctrl.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=12.0, standstill=False,
      gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
      navi_data=navi_red, navi_updated=False, dt=0.05, now=t,
    )
    assert obs is not None and len(obs) == 13 and fstop is False
    assert ctrl.state == "stop"
    expected_eff = 60.0 - 0.6 - CITS_BASE_STOP_LINE_MARGIN_M
    assert abs(float(obs[0]) - (expected_eff + 5.6)) < 0.05

    # Stopped right at stop line even when C-ITS reports dist=0 while red -> holds standstill!
    t += 0.5
    ctrl.est_dist_m = 1.5
    obs2, fstop2 = ctrl.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=0.2, standstill=True,
      gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
      navi_data=_make_navi(dist=0, red=True, green=False, red_s=5), navi_updated=True, dt=0.05, now=t,
    )
    assert obs2 is not None and fstop2 is True
    assert float(obs2[0]) < 5.6  # tightened below stop_distance to hold crisp standstill at stop line

    # Instant 0-frame release when green turns on!
    t += 0.05
    obs3, fstop3 = ctrl.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=0.0, standstill=True,
      gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
      navi_data=_make_navi(dist=0, red=False, green=True, green_s=30), navi_updated=True, dt=0.05, now=t,
    )
    assert obs3 is None and fstop3 is False and ctrl.state == "green"

  def test_korean_4bulb_red_plus_left_arrow_and_blinker(self):
    ctrl = CitsTrafficLightController()
    t = 200.0
    navi_rl = _make_navi(dist=50, red=True, left=True, green=False, left_s=15)

    # Going straight (no blinker) at Red+Left -> MUST STOP
    for i in range(2):
      obs, _ = ctrl.update(
        enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=10.0, standstill=False,
        gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
        navi_data=navi_rl, navi_updated=(i == 0), dt=0.05, now=t + i * 0.05,
      )
    assert obs is not None and ctrl.state == "stop"

    # Driver turns ON left blinker -> left arrow is green -> IMMEDIATE GO!
    obs_l, _ = ctrl.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=10.0, standstill=False,
      gas_pressed=False, left_blinker=True, right_blinker=False, long_active=True,
      navi_data=navi_rl, navi_updated=False, dt=0.05, now=t + 0.10,
    )
    assert obs_l is None and ctrl.state == "green"

    # Left blinker ON, pure red (no left arrow) -> MUST STOP
    navi_r = _make_navi(dist=45, red=True, left=False, green=False, red_s=20)
    for i in range(2):
      obs_lr, _ = ctrl.update(
        enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=8.0, standstill=False,
        gas_pressed=False, left_blinker=True, right_blinker=False, long_active=True,
        navi_data=navi_r, navi_updated=(i == 0), dt=0.05, now=t + 0.20 + i * 0.05,
      )
    assert obs_lr is not None and ctrl.state == "stop"

  def test_ending_green_pre_red_and_dilemma_zone_guard(self):
    # Ending green (2s left) at 65m, 12 m/s (tta=5.3s > 2.5s, comfort stop fits) -> pre_red decel
    ctrl = CitsTrafficLightController()
    t = 300.0
    navi_g2 = _make_navi(dist=65, red=False, green=True, green_s=2)
    for i in range(2):
      obs, _ = ctrl.update(
        enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=12.0, standstill=False,
        gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
        navi_data=navi_g2, navi_updated=(i == 0), dt=0.05, now=t + i * 0.05,
      )
    assert obs is not None and ctrl.state == "pre_red"

    # Dilemma zone: sudden red at 10m while moving 15 m/s (req_decel > 3.2 m/s^2) -> DO NOT SLAM BRAKES
    ctrl2 = CitsTrafficLightController()
    obs_d, fstop_d = ctrl2.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=15.0, standstill=False,
      gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
      navi_data=_make_navi(dist=10, red=True, green=False, red_s=20), navi_updated=True, dt=0.05, now=t,
    )
    assert obs_d is None and fstop_d is False and ctrl2.state == "dilemma" and ctrl2.dilemma_pass_latched is True

    # Next intersection (+90m jump) resets dilemma latch cleanly
    for i in range(2):
      obs_next, _ = ctrl2.update(
        enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=14.0, standstill=False,
        gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
        navi_data=_make_navi(dist=95, red=True, green=False, red_s=25), navi_updated=(i == 0), dt=0.05, now=t + 2.0 + i * 0.05,
      )
    assert obs_next is not None and ctrl2.state == "stop"

  def test_driver_gas_override_and_highway_suppression(self):
    ctrl = CitsTrafficLightController()
    t = 400.0
    # Highway must NEVER engage
    for i in range(3):
      obs_hw, _ = ctrl.update(
        enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=20.0, standstill=False,
        gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
        navi_data=_make_navi(dist=80, red=True, highway=True), navi_updated=(i == 0), dt=0.05, now=t + i * 0.05,
      )
    assert obs_hw is None and ctrl.state == "idle"

    # City red active, then gas tap overrides & latches for this intersection
    navi_r = _make_navi(dist=50, red=True)
    for i in range(2):
      obs, _ = ctrl.update(
        enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=10.0, standstill=False,
        gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
        navi_data=navi_r, navi_updated=(i == 0), dt=0.05, now=t + 1.0 + i * 0.05,
      )
    assert obs is not None

    obs_g, _ = ctrl.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=10.0, standstill=False,
      gas_pressed=True, left_blinker=False, right_blinker=False, long_active=True,
      navi_data=navi_r, navi_updated=False, dt=0.05, now=t + 1.15,
    )
    assert obs_g is None and ctrl.state == "override"
    # Remains overridden after releasing gas until leaving intersection
    obs_g2, _ = ctrl.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=10.0, standstill=False,
      gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
      navi_data=_make_navi(dist=42, red=True), navi_updated=True, dt=0.05, now=t + 1.5,
    )
    assert obs_g2 is None and ctrl.state == "override"

  def test_mpc_integration_brakes_smoothly_for_cits_stop_line(self):
    from openpilot.selfdrive.controls.lib.drive_helpers import should_stop
    from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, T_IDXS

    mpc = LongitudinalMpc()
    no_lead = SimpleNamespace(
      leadOne=SimpleNamespace(present=False, dRel=0.0, vLead=0.0, aLeadK=0.0, aLeadTau=1.0, modelProb=0.0),
      leadTwo=SimpleNamespace(present=False, dRel=0.0, vLead=0.0, aLeadK=0.0, aLeadTau=1.0, modelProb=0.0),
    )

    # Closed-loop approach from 60 m at 14 m/s (50 km/h) -> must stop cleanly ~1.0-2.0 m before stop line
    ctrl = CitsTrafficLightController()
    v, a, dist = 14.0, 0.0, 60.0
    t = 500.0
    min_a = 0.0
    for step in range(240):
      navi = _make_navi(dist=max(0, int(round(dist))), red=True, green=False, red_s=25)
      obs, fstop = ctrl.update(
        enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=v, standstill=(v < 0.05),
        gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
        navi_data=navi, navi_updated=(step % 6 == 0), dt=0.05, now=t,
      )
      mpc.set_cur_state(v, a)
      mpc.update(None, no_lead, extra_obstacles=[obs] if obs is not None else None)
      assert mpc.solution_status == 0
      a_plan = float(np.interp(0.4, T_IDXS, mpc.a_solution))
      if should_stop(v, a_plan) or fstop:
        a = max(-2.0, min(a_plan, a - 0.7 * 0.05))
      else:
        a = a_plan
      min_a = min(min_a, a)
      v = max(0.0, v + a * 0.05)
      dist = dist - v * 0.05
      t += 0.05

    assert -3.5 <= min_a <= -1.2
    assert v < 0.05
    assert 0.5 <= dist <= 2.5
    assert ctrl.state == "stop"

    # Light turns green -> instant release & positive cruise accel
    obs_g, fstop_g = ctrl.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=0.0, standstill=True,
      gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
      navi_data=_make_navi(dist=int(round(dist)), red=False, green=True, green_s=30),
      navi_updated=True, dt=0.05, now=t + 0.05,
    )
    assert obs_g is None and fstop_g is False and ctrl.state == "green"

  def test_turzx_hud_cits_stop_badge_render(self):
    from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState, TurzxHudRenderer

    st = HudTelemetryState()
    st.onroad = True
    st.enabled = True
    st.gear = "D"
    st.v_kph = 42.0
    st.set_kph = 50.0
    st.ts_distance = 45
    st.ts_red = True
    st.ts_red_s = 18
    st.apply_cits_stop_status({"active": True, "state": "stop", "dist_m": 43.5, "remain_s": 18})
    assert st.cits_stop_active is True and st.cits_stop_state == "stop"

    renderer = TurzxHudRenderer()
    img = renderer.render(st, {"page": 1, "theme": "dark", "auto_park_summary": False}, {}, None)
    assert img.size == (1920, 462)

  def test_cits_diag_jsonl_logging_throttle_and_transitions(self, tmp_path, monkeypatch):
    monkeypatch.setenv("NPILOT_ERROR_LOG_DIR", str(tmp_path))
    ctrl = CitsTrafficLightController()

    # Idle frames must write zero diagnostic records
    assert ctrl.maybe_log_diag(
      v_ego=12.0, a_ego=0.0, a_mpc=0.0, a_target=0.0, mpc_source="cruise",
      should_stop=False, cits_should_stop=False, x_virtual=None,
      long_active=True, gas_pressed=False, brake_pressed=False, now=1.0,
    ) is False
    assert list(tmp_path.glob("cits_diag_*.jsonl")) == []

    # Active red stop -> immediate write on transition, throttled at 0.5 s while braking
    navi_r = _make_navi(dist=55, red=True, red_s=20)
    ctrl.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=12.0, standstill=False,
      gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
      navi_data=navi_r, navi_updated=True, dt=0.05, now=1.0,
    )
    obs, fstop = ctrl.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=12.0, standstill=False,
      gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
      navi_data=navi_r, navi_updated=False, dt=0.05, now=1.05,
    )
    assert obs is not None and ctrl.state == "stop"
    assert ctrl.maybe_log_diag(
      v_ego=12.0, a_ego=-0.5, a_mpc=-1.6, a_target=-1.6, mpc_source="lead0",
      should_stop=False, cits_should_stop=fstop, x_virtual=float(obs[0]),
      long_active=True, gas_pressed=False, brake_pressed=False, lead_d=None, now=1.05,
    ) is True
    # 0.2 s later (same state) -> throttled
    assert ctrl.maybe_log_diag(
      v_ego=11.5, a_ego=-1.2, a_mpc=-1.7, a_target=-1.7, mpc_source="lead0",
      should_stop=False, cits_should_stop=fstop, x_virtual=float(obs[0]),
      long_active=True, gas_pressed=False, brake_pressed=False, lead_d=None, now=1.25,
    ) is False
    # 0.6 s later -> logged
    assert ctrl.maybe_log_diag(
      v_ego=10.5, a_ego=-1.5, a_mpc=-1.8, a_target=-1.8, mpc_source="lead0",
      should_stop=False, cits_should_stop=fstop, x_virtual=float(obs[0]),
      long_active=True, gas_pressed=False, brake_pressed=False, lead_d=None, now=1.65,
    ) is True

    # Immediate log on green transition
    ctrl.update(
      enabled=True, stop_offset_m=0.0, stop_distance=5.6, v_ego=0.0, standstill=True,
      gas_pressed=False, left_blinker=False, right_blinker=False, long_active=True,
      navi_data=_make_navi(dist=2, red=False, green=True, green_s=25),
      navi_updated=True, dt=0.05, now=1.70,
    )
    assert ctrl.state == "green"
    assert ctrl.maybe_log_diag(
      v_ego=0.0, a_ego=0.0, a_mpc=1.2, a_target=1.0, mpc_source="cruise",
      should_stop=False, cits_should_stop=False, x_virtual=None,
      long_active=True, gas_pressed=False, brake_pressed=False, now=1.70,
    ) is True

    files = list(tmp_path.glob("cits_diag_*.jsonl"))
    assert len(files) == 1
    rows = [json.loads(line) for line in files[0].read_text(encoding="utf-8").splitlines() if line.strip()]
    assert len(rows) == 3
    assert rows[0]["src"] == "ctrl" and rows[0]["state"] == "stop" and rows[0]["lamps"] == "R"
    assert rows[2]["state"] == "green" and rows[2]["lamps"] == "G" and rows[2]["active"] is False

  def test_cits_rx_diag_logging_no_false_clear_on_road_limit_packet(self, tmp_path, monkeypatch):
    monkeypatch.setenv("NPILOT_ERROR_LOG_DIR", str(tmp_path))
    from openpilot.selfdrive.controls.neokii.navi_controller import NaviServer

    srv = NaviServer.__new__(NaviServer)
    srv.lock = __import__("threading").Lock()
    srv.json_road_limit = None
    srv.json_traffic_signal = None
    srv.active = 0
    srv.last_updated = 0.0
    srv.last_ts_updated = 0.0
    srv.last_updated_active = 0.0
    srv.last_valid_data_mono = 0.0
    srv.remote_addr = None
    srv.rx_packets = 0
    srv.last_rx_mono = 0.0
    srv.last_remote_ip = ""
    srv.last_error_msg = ""
    srv.last_raw_keys = []
    srv.last_raw_preview = ""
    srv.last_raw_active = 0
    srv.nda_empty_packets = 0
    srv._cits_rx_log_state = {}

    # 1. Red light packet -> logged
    srv._ingest_nda_json(
      {"active": 1, "traffic_signal": {"isRedLightOn": True, "redLightRemainTime": 18, "distance": 62}},
      ("192.168.43.1", 3843),
    )
    # 2. Road-limit-only packet without traffic_signal key -> must NOT log false clear
    srv._ingest_nda_json(
      {"active": 1, "road_limit_speed": 50, "is_highway": False},
      ("192.168.43.1", 3843),
    )
    # 3. Lamp switches to green -> logged immediately
    srv._ingest_nda_json(
      {"active": 1, "traffic_signal": {"isGreenLightOn": True, "greenLightRemainTime": 25, "distance": 4}},
      ("192.168.43.1", 3843),
    )
    # 4. Explicit all-off clear -> logged once as clear
    srv._ingest_nda_json(
      {"active": 1, "traffic_signal": {"isRedLightOn": False, "isGreenLightOn": False, "isLeftLightOn": False, "distance": 0}},
      ("192.168.43.1", 3843),
    )

    files = list(tmp_path.glob("cits_diag_*.jsonl"))
    assert len(files) == 1
    rows = [json.loads(line) for line in files[0].read_text(encoding="utf-8").splitlines() if line.strip()]
    assert len(rows) == 3
    assert rows[0]["src"] == "rx_nda" and rows[0]["r"] is True and rows[0]["dist"] == 62
    assert rows[1]["g"] is True and rows[1]["dist"] == 4
    assert rows[2]["ev"] == "clear"

  def test_drive_summary_cits_tracking(self):
    from openpilot.selfdrive.controls.neokii.drive_summary import DriveSessionAccumulator

    acc = DriveSessionAccumulator(started_ts=1700000000.0, car="Kia EV4 2025", git_commit="test")
    cs_move = SimpleNamespace(vEgo=12.0, aEgo=-1.2, standstill=False, brakePressed=False, gasPressed=False,
                              steeringPressed=False, steeringTorque=0.0, steeringAngleDeg=0.0, steeringRateDeg=0.0,
                              cruiseState=SimpleNamespace(enabled=True, speed=15.0, leadDistanceBars=2),
                              exState=SimpleNamespace(autoHold=0, navSpeedLimit=50, slowingDownAlert=False, cruiseMaxSpeed=50.0, applyMaxSpeed=50.0))
    cs_stop = SimpleNamespace(vEgo=0.0, aEgo=0.0, standstill=True, brakePressed=False, gasPressed=False,
                              steeringPressed=False, steeringTorque=0.0, steeringAngleDeg=0.0, steeringRateDeg=0.0,
                              cruiseState=SimpleNamespace(enabled=True, speed=15.0, leadDistanceBars=2),
                              exState=SimpleNamespace(autoHold=0, navSpeedLimit=50, slowingDownAlert=False, cruiseMaxSpeed=50.0, applyMaxSpeed=50.0))
    navi_red = _make_navi(dist=40, red=True, red_s=15)
    navi_red.active = 1
    navi_red.camLimitSpeed = 0
    navi_red.camLimitSpeedLeftDist = 0
    navi_red.camType = 0
    navi_red.sectionLimitSpeed = 0
    navi_red.sectionLeftDist = 0

    # Pre-red -> stop -> green release -> dilemma
    acc.feed(0.2, car_state=cs_move, navi_data=navi_red,
             cits_status={"active": True, "state": "pre_red", "dist_m": 45.0, "remain_s": 2})
    acc.feed(0.2, car_state=cs_move, navi_data=navi_red,
             cits_status={"active": True, "state": "stop", "dist_m": 20.0, "remain_s": 15})
    acc.feed(0.2, car_state=cs_stop, navi_data=navi_red,
             cits_status={"active": True, "state": "stop", "dist_m": 1.4, "remain_s": 14})
    acc.feed(0.2, car_state=cs_stop, navi_data=navi_red,
             cits_status={"active": False, "state": "green", "dist_m": 1.4, "remain_s": 25})
    acc.feed(0.2, car_state=cs_move, navi_data=navi_red,
             cits_status={"active": False, "state": "dilemma", "dist_m": 8.0, "remain_s": 12})

    d = acc.to_dict()
    cits = d["cits"]
    assert cits["rx_s"] == pytest.approx(1.0, abs=0.05)
    assert cits["stop_s"] == pytest.approx(0.6, abs=0.05)
    assert cits["pre_red_count"] == 1
    assert cits["stop_count"] == 1
    assert cits["dilemma_count"] == 1
    assert len(cits["events"]) == 2
    assert cits["events"][0]["state"] == "pre_red->stop"
    assert cits["events"][0]["min_dist_m"] == 1.4
    assert cits["events"][0]["min_v_kph"] == 0.0
    assert cits["events"][0]["end_reason"] == "green"
    assert cits["events"][1]["state"] == "dilemma"
