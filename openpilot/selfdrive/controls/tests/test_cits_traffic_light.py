from types import SimpleNamespace
import numpy as np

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
