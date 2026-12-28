import struct
from collections import deque

from openpilot.selfdrive.controls.neokii.ev4_adas_navi import (
  CANFD_GPS_COORD_SCALE,
  CANFD_GPS_HEADING_SCALE,
  EV4_NAVI_BUS0_ADDRS,
  EV4_NAVI_BUS1_ADDRS,
  Ev4AdasNaviManager,
  Ev4SectionAverage,
)


def _pack_364(*, link_class=5, frw_info=0, speed_limit=60, country_code=410, map_source=1, toll=0, tunnel=0) -> bytes:
  val = (
    (link_class & 0x7)
    | ((frw_info & 0x7) << 3)
    | ((speed_limit & 0xFF) << 8)
    | ((country_code & 0x3FF) << 16)
    | ((map_source & 0x7) << 27)
    | ((toll & 0x3) << 30)
    | ((tunnel & 0x3) << 38)
  )
  return b"\x00" * 8 + val.to_bytes(8, "little")


def _pack_363(*, pos_offset=120, cyclic=1, range_avg=0, map_lanes=4) -> bytes:
  val = (
    (pos_offset & 0x1FFF)
    | ((cyclic & 0x3) << 19)
    | ((range_avg & 0x1FF) << 21)
    | ((map_lanes & 0xF) << 50)
  )
  return b"\x00" * 8 + val.to_bytes(8, "little")


def _pack_099(*, offset=100, path_idx=8, route_state=1, road_class=5, fow=3, seg_lanes=4) -> bytes:
  val = (
    (offset & 0x1FFF)
    | ((path_idx & 0x3F) << 13)
    | ((route_state & 0x3) << 22)
    | ((road_class & 0x7) << 24)
    | ((fow & 0xF) << 32)
    | ((seg_lanes & 0xF) << 36)
  )
  return b"\x00" * 8 + val.to_bytes(8, "little") + b"\x00" * 8


def _pack_09a(*, offset=180, path_idx=8, sub_flags=0, branch_type=0xA9, road_attr=8, angle_deg=-90.0) -> bytes:
  raw_ang = max(-128, min(127, int(round(angle_deg / 1.40625))))
  val = (
    (offset & 0x1FFF)
    | ((path_idx & 0x3F) << 13)
    | ((sub_flags & 0x7) << 21)
    | ((branch_type & 0xFF) << 24)
    | ((road_attr & 0xFF) << 32)
    | ((raw_ang & 0xFF) << 40)
  )
  return b"\x00" * 8 + val.to_bytes(8, "little") + b"\x00" * 8


def _pack_094_section(*, offset=50, path_idx=8, length_m=2000, speed_kph=80) -> bytes:
  dist_raw = int(round(length_m / 20.0)) & 0x3FF
  spd_code = (speed_kph // 5) + 1
  v1 = (spd_code << 5)
  val = (
    (offset & 0x1FFF)
    | ((path_idx & 0x3F) << 13)
    | (dist_raw << 23)
    | (0 << 33)
    | ((v1 & 0x3FF) << 43)
    | (16 << 53)
  )
  return b"\x00" * 8 + val.to_bytes(8, "little") + b"\x00" * 16


def _pack_2a3(
  *,
  display_type=0x43,
  side_street=0x0000,
  direction_raw=0x00,
  dist_u16=300,
  scale=0,
  dist_dec=0,
  next_dist_u16=0xFFFF,
  next_scale=0,
  next_dec=0,
) -> bytes:
  buf = bytearray(24)
  buf[8] = display_type & 0xFF
  buf[9:11] = (side_street & 0xFFFF).to_bytes(2, "little")
  buf[11] = direction_raw & 0xFF
  buf[12:14] = (dist_u16 & 0xFFFF).to_bytes(2, "little")
  buf[14] = scale & 0x0F
  buf[15] = (dist_dec & 0x0F) << 4
  buf[17] = ((next_scale & 0x0F) << 4) | (next_dec & 0x0F)
  buf[20:22] = (next_dist_u16 & 0xFFFF).to_bytes(2, "little")
  return bytes(buf)


def _pack_380(*, warn_code=0x00, speed_limit=60, size=24) -> bytes:
  buf = bytearray(size)
  if size > 10:
    buf[10] = warn_code & 0xFF
  if size > 12:
    buf[12] = speed_limit & 0xFF
  return bytes(buf)


def _pack_206(*, lat=37.5665, lon=126.9780, heading_deg=90.0, speed_ms=15.0, raw_lat=None, raw_lon=None) -> bytes:
  buf = bytearray(32)
  rlat = int(round(lat / CANFD_GPS_COORD_SCALE)) if raw_lat is None else raw_lat
  rlon = int(round(lon / CANFD_GPS_COORD_SCALE)) if raw_lon is None else raw_lon
  rhdg = 0xFFFF if heading_deg is None else int(round((heading_deg % 360.0) / CANFD_GPS_HEADING_SCALE))
  rspd = int(round(speed_ms / 0.01))
  buf[16:24] = struct.pack("<ii", rlat, rlon)
  buf[24:28] = struct.pack("<HH", rhdg, rspd)
  return bytes(buf)


class TestEv4StockNavi:
  def test_tbt_24b_stock_vs_carplay_0x41_and_0x48(self):
    mgr = Ev4AdasNaviManager()
    t = 100.0
    # Highway link_class=1: 0x48 must decode as loop ramp (straight), NOT U-turn
    mgr.feed_frame(0, 0x364, _pack_364(link_class=1, speed_limit=100), now=t)
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x48, side_street=0x0000, dist_u16=200), now=t)
    d = mgr.to_dict(t)["tbt"]
    assert d["active"] is True
    assert d["direction"] == "straight"
    assert d["turn_info"] == 9
    assert d["mode"] == "stock"

    # City road link_class=5: 0x48 decodes as U-turn
    t += 0.2
    mgr.feed_frame(0, 0x364, _pack_364(link_class=5, speed_limit=50), now=t)
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x48, side_street=0x0000, dist_u16=150), now=t)
    d = mgr.to_dict(t)["tbt"]
    assert d["direction"] == "uturn"
    assert d["turn_info"] == 7

    # 0x41 Stock = fork_left vs 0x41 CarPlay (side_street=0xFFFF) = straight
    t += 0.2
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x41, side_street=0x0000, dist_u16=250), now=t)
    d_stock = mgr.to_dict(t)["tbt"]
    assert d_stock["direction"] == "fork_left" and d_stock["turn_info"] == 3 and d_stock["mode"] == "stock"

    t += 0.2
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x41, side_street=0xFFFF, dist_u16=250), now=t)
    d_cp = mgr.to_dict(t)["tbt"]
    assert d_cp["direction"] == "straight" and d_cp["turn_info"] == 9 and d_cp["mode"] == "carplay"

    # 32-byte CAM_0x2a3 must be rejected
    assert mgr.feed_frame(0, 0x2A3, b"\x00" * 32, now=t + 0.1) is False

  def test_tbt_stock_stepdown_bias_and_roundabout_continuity(self):
    mgr = Ev4AdasNaviManager()
    t = 100.0
    mgr.update_vehicle_state(v_ego_ms=20.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, now=t)
    mgr.feed_frame(0, 0x364, _pack_364(link_class=5, speed_limit=60), now=t)
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x43, side_street=0x0000, dist_u16=400, next_dist_u16=600), now=t)
    d0 = mgr.to_dict(t)["tbt"]
    assert d0["dist_m"] == 400.0
    assert d0["next_dist_m"] == 600.0

    # Step down 400 -> 300 at 20 m/s: empirical bias = max(30, 50 - 0.6*20) = 38.0 -> 338.0m
    t += 0.5
    mgr.update_vehicle_state(v_ego_ms=20.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, now=t)
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x43, side_street=0x0000, dist_u16=300), now=t)
    d1 = mgr.to_dict(t)["tbt"]
    assert abs(d1["dist_m"] - 338.0) < 0.2

    # Odometer countdown over 1.0s at 20 m/s -> 318.0m
    t += 1.0
    mgr.update_vehicle_state(v_ego_ms=20.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, now=t)
    d2 = mgr.to_dict(t)["tbt"]
    assert abs(d2["dist_m"] - 318.0) < 0.2

    # Stock roundabout continuity: 0x60 at 20m on link_class=6 -> short 0x43 (35m) keeps roundabout (10)
    t += 1.0
    mgr.feed_frame(0, 0x364, _pack_364(link_class=6, speed_limit=40), now=t)
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x60, side_street=0x0000, dist_u16=20), now=t)
    assert mgr.to_dict(t)["tbt"]["direction"] == "roundabout"
    t += 0.2
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x43, side_street=0x0000, dist_u16=35), now=t)
    dr = mgr.to_dict(t)["tbt"]
    assert dr["direction"] == "roundabout" and dr["turn_info"] == 10

    # CarPlay roundabout 0x44
    t += 0.5
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x44, side_street=0xFFFF, dist_u16=90), now=t)
    dcp = mgr.to_dict(t)["tbt"]
    assert dcp["direction"] == "roundabout" and dcp["turn_info"] == 10 and dcp["mode"] == "carplay"

  def test_tbt_carplay_transition_guard_and_stale_freeze(self):
    mgr = Ev4AdasNaviManager()
    t = 100.0
    mgr.update_vehicle_state(v_ego_ms=10.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, now=t)
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x43, side_street=0xFFFF, dist_u16=50), now=t)
    assert mgr.to_dict(t)["tbt"]["active"] is True

    # Icon changes (0x43 -> 0x46) while reusing stale 50m distance: held pending for 150ms
    t += 0.05
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x46, side_street=0xFFFF, dist_u16=50), now=t)
    assert mgr.to_dict(t)["tbt"]["active"] is False

    # Same icon+distance persists past 150ms -> confirmed active
    t += 0.16
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x46, side_street=0xFFFF, dist_u16=50), now=t)
    d_conf = mgr.to_dict(t)["tbt"]
    assert d_conf["active"] is True and d_conf["direction"] == "left"

    # CarPlay freezes at 50m while vehicle travels 70m (> 60m threshold): floor unclamps -> 0.0m
    for _ in range(7):
      t += 1.0
      mgr.update_vehicle_state(v_ego_ms=10.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, now=t)
    assert mgr.to_dict(t)["tbt"]["dist_m"] == 0.0

  def test_lane_pos_1ea_and_363_and_099_ff_padding(self):
    mgr = Ev4AdasNaviManager()
    t = 100.0

    # 0x1EA byte 15: 2/4 lane
    raw_1ea = bytearray(32)
    raw_1ea[15] = (2 << 4) | 4
    assert mgr.feed_frame(2, 0x1EA, bytes(raw_1ea), now=t) is True
    lc = mgr.to_dict(t)["lane_cam"]
    assert lc["current_lane"] == 2 and lc["lane_count"] == 4 and lc["lane_pos_valid"] is True and lc["lane_pos_label"] == "2/4차로"

    # Invalid 0xFF and lane > count rejected
    raw_1ea[15] = 0xFF
    mgr.feed_frame(2, 0x1EA, bytes(raw_1ea), now=t + 0.1)
    assert mgr.to_dict(t + 0.1)["lane_cam"]["lane_pos_valid"] is False
    raw_1ea[15] = (5 << 4) | 4
    mgr.feed_frame(2, 0x1EA, bytes(raw_1ea), now=t + 0.2)
    assert mgr.to_dict(t + 0.2)["lane_cam"]["lane_pos_valid"] is False

    # 0x363 Bus 0 16B valid; Bus 1 32B ignored; range_avg 510 rejected
    assert mgr.feed_frame(1, 0x363, b"\x00" * 32, now=t) is False
    assert mgr.feed_frame(0, 0x363, _pack_363(pos_offset=200, range_avg=510, map_lanes=4), now=t) is True
    ad0 = mgr.to_dict(t)["adasis"]
    assert ad0["map_lane_count"] == 4
    assert ad0["pos_range_avg_speed_kph"] == 0
    assert ad0["pos_live"] is False  # 510 boot-invalid blocks pos_live

    mgr.feed_frame(0, 0x364, _pack_364(link_class=1, speed_limit=100), now=t)
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=200, range_avg=100, map_lanes=4), now=t)
    ad1 = mgr.to_dict(t)["adasis"]
    assert ad1["pos_live"] is True and ad1["pos_range_avg_speed_kph"] == 100

    # 0x099 sets selected route + segment lanes; all-FF padding does NOT cancel route
    mgr.feed_frame(0, 0x099, _pack_099(path_idx=8, route_state=1, fow=3, seg_lanes=4), now=t)
    assert mgr.to_dict(t)["adasis"]["route_state"] == 1
    assert mgr.to_dict(t)["adasis"]["segment_lane_count"] == 4
    assert mgr.feed_frame(0, 0x099, b"\x00" * 8 + b"\xff" * 16, now=t + 0.5) is False
    assert mgr.to_dict(t + 0.5)["adasis"]["route_state"] == 1

  def test_380_bus1_exact_flag_school_zone_and_section_average(self):
    mgr = Ev4AdasNaviManager()
    t = 100.0
    mgr.feed_frame(0, 0x364, _pack_364(link_class=5, speed_limit=50), now=t)

    # Bus 0 8-byte 0x380 rejected
    assert mgr.feed_frame(0, 0x380, _pack_380(warn_code=0x10, speed_limit=80, size=8), now=t) is False

    # Bus 1 24B 0x380 with warn_code=0x1b MUST NOT trigger section_alert (old bitmask bug!)
    assert mgr.feed_frame(1, 0x380, _pack_380(warn_code=0x1B, speed_limit=60, size=24), now=t) is True
    tsr = mgr.to_dict(t)["tsr"]
    assert tsr["section_alert"] is False
    assert tsr["warn_code_380"] == 0x1B

    # Bus 1 24B 0x380 with warn_code=0x10 triggers section_alert & section_active
    t += 0.2
    mgr.feed_frame(1, 0x380, _pack_380(warn_code=0x10, speed_limit=80, size=24), now=t)
    snap = mgr.to_dict(t)
    assert snap["tsr"]["section_alert"] is True
    assert snap["adasis"]["section_active"] is True
    assert snap["adasis"]["section_speed_kph"] == 80

    # 30 km/h school zone on city road holds 4.5s through dropouts, suppressed on highway
    t += 0.5
    mgr.feed_frame(1, 0x380, _pack_380(warn_code=0x00, speed_limit=30, size=24), now=t)
    assert mgr.to_dict(t)["adasis"]["school_zone_380"] is True
    mgr.feed_frame(1, 0x380, _pack_380(warn_code=0x00, speed_limit=0, size=24), now=t + 2.0)
    assert mgr.to_dict(t + 2.0)["adasis"]["school_zone_380"] is True
    mgr.feed_frame(0, 0x364, _pack_364(link_class=1, speed_limit=100), now=t + 2.1)
    assert mgr.to_dict(t + 2.1)["adasis"]["school_zone_380"] is False

    # Ev4SectionAverage banked time + early-exit cancellation by explicit 0x2A3 TBT
    mgr2 = Ev4AdasNaviManager()
    t2 = 200.0
    mgr2.feed_frame(0, 0x364, _pack_364(link_class=1, speed_limit=80), now=t2)
    mgr2.feed_frame(0, 0x099, _pack_099(path_idx=8, route_state=1), now=t2)
    mgr2.feed_frame(0, 0x094, _pack_094_section(offset=10, path_idx=8, length_m=2000, speed_kph=80), now=t2)
    # Drive slowly at 60 km/h (16.67 m/s) for 30s inside 80 km/h section -> banks ~7.5s
    for i in range(30):
      t2 += 1.0
      mgr2.update_vehicle_state(v_ego_ms=60.0 / 3.6, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, now=t2)
    s = mgr2.to_dict(t2)["adasis"]
    assert s["section_active"] is True
    assert s["section_bank_s"] > 5.0
    assert s["section_allowance_kph"] > 85.0
    assert 55.0 <= s["section_avg_kph"] <= 65.0

    # Explicit 0x2A3 fork_right 300m ahead (< remaining ~1510m - 150m) cancels section early
    mgr2.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x42, side_street=0x0000, dist_u16=300), now=t2)
    s_exit = mgr2.to_dict(t2)["adasis"]
    assert s_exit["section_early_exit"] is True
    assert s_exit["section_active"] is False

  def test_navi_turn_selected_route_compound_rejection_and_tbt_priority(self):
    mgr = Ev4AdasNaviManager()
    t = 300.0
    mgr.feed_frame(0, 0x364, _pack_364(link_class=5, speed_limit=50), now=t)
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=3), now=t)
    mgr.feed_frame(0, 0x099, _pack_099(path_idx=8, route_state=1), now=t)

    # Stub after segment reset timestamp (t + 0.1) with -90 deg left turn at 180m
    t += 0.1
    mgr.feed_frame(0, 0x09A, _pack_09a(offset=180, path_idx=8, branch_type=0xA9, road_attr=8, angle_deg=-90.0), now=t)
    # Must wait 1.0s creation hold
    assert mgr.to_dict(t + 0.4)["tbt"]["active"] is False

    # After 1.1s hold -> active ADASIS horizon turn (turn_source=2)
    t_eval = t + 1.1
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=3), now=t_eval)
    snap = mgr.to_dict(t_eval)
    assert snap["adasis"]["horizon_turn"]["active"] is True
    assert snap["tbt"]["active"] is True
    assert snap["tbt"]["turn_source"] == 2
    assert snap["tbt"]["mode"] == "adasis"
    assert snap["tbt"]["direction"] == "left"
    assert abs(snap["tbt"]["dist_m"] - 180.0) < 1.0

    # Suppressed on highway (link_class=1)
    mgr.feed_frame(0, 0x364, _pack_364(link_class=1, speed_limit=100), now=t_eval)
    assert mgr.to_dict(t_eval)["adasis"]["horizon_turn"]["active"] is False

    # Explicit 0x2A3 TBT takes unconditional priority (turn_source=1)
    mgr.feed_frame(0, 0x364, _pack_364(link_class=5, speed_limit=50), now=t_eval + 0.1)
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x43, side_street=0x0000, dist_u16=120), now=t_eval + 0.1)
    snap2 = mgr.to_dict(t_eval + 0.1)
    assert snap2["tbt"]["turn_source"] == 1
    assert snap2["tbt"]["direction"] == "right"
    assert snap2["adasis"]["horizon_turn"]["active"] is False

    # Compound turn rejection: two -90 deg turns 30m apart (|angle1 + angle2| = 180 > 135)
    mgr3 = Ev4AdasNaviManager()
    t3 = 400.0
    mgr3.feed_frame(0, 0x364, _pack_364(link_class=5, speed_limit=50), now=t3)
    mgr3.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=2), now=t3)
    mgr3.feed_frame(0, 0x099, _pack_099(path_idx=8, route_state=1), now=t3)
    mgr3.feed_frame(0, 0x09A, _pack_09a(offset=150, path_idx=8, angle_deg=-90.0), now=t3 + 0.1)
    mgr3.feed_frame(0, 0x09A, _pack_09a(offset=180, path_idx=8, angle_deg=-90.0), now=t3 + 0.2)
    mgr3.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=2), now=t3 + 1.4)
    assert mgr3.to_dict(t3 + 1.4)["adasis"]["horizon_turn"]["active"] is False

  def test_vehicle_gps_206_valid_invalid_and_frozen(self):
    mgr = Ev4AdasNaviManager()
    t = 500.0
    assert mgr.feed_frame(0, 0x206, _pack_206(lat=37.5665, lon=126.9780, heading_deg=90.0, speed_ms=15.0), now=t) is True
    g = mgr.to_dict(t)["gps"]
    assert g["valid"] is True and g["frozen"] is False
    assert abs(g["lat"] - 37.5665) < 1e-4 and abs(g["lon"] - 126.9780) < 1e-4
    assert abs(g["heading_deg"] - 90.0) < 0.2

    # Invalid sentinel rejected
    mgr.feed_frame(0, 0x206, _pack_206(raw_lat=0x7FFFFFFF, raw_lon=0x7FFFFFFF), now=t + 0.2)
    assert mgr.to_dict(t + 0.2)["gps"]["valid"] is False

    # Restore valid, then travel 40m with frozen coordinates -> frozen=True, valid=False
    t += 0.4
    mgr.feed_frame(0, 0x206, _pack_206(lat=37.5665, lon=126.9780, heading_deg=90.0, speed_ms=10.0), now=t)
    mgr.update_vehicle_state(v_ego_ms=10.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, now=t)
    for _ in range(5):
      t += 0.8
      mgr.update_vehicle_state(v_ego_ms=10.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, now=t)
      mgr.feed_frame(0, 0x206, _pack_206(lat=37.5665, lon=126.9780, heading_deg=90.0, speed_ms=10.0), now=t)
    gf = mgr.to_dict(t)["gps"]
    assert gf["frozen"] is True and gf["valid"] is False

    # Coordinates move ~11m -> unfrozen & valid again
    t += 0.2
    mgr.feed_frame(0, 0x206, _pack_206(lat=37.5666, lon=126.9780, heading_deg=90.0, speed_ms=10.0), now=t)
    gok = mgr.to_dict(t)["gps"]
    assert gok["frozen"] is False and gok["valid"] is True

  def test_navi_controller_section_allowance_and_school_zone(self):
    from openpilot.selfdrive.controls.neokii.navi_controller import SpeedLimiter
    sl = SpeedLimiter()
    # Inside section with banked-time allowance 96.5 km/h
    adasis_sec = {
      "link_class": 1,
      "speed_limit_kph": 80,
      "section_active": True,
      "section_speed_kph": 80,
      "section_dist_m": 900.0,
      "section_allowance_kph": 96.5,
      "cam_speed_kph": 0,
      "cam_dist_m": 0.0,
      "bump_dist_m": 0.0,
    }
    tgt, lim, dist, _first, ctype, src = sl._get_max_speed_from_adasis(adasis_sec, 95.0, True)
    assert src == "ADASIS_SEC" and ctype == 4
    assert abs(tgt - 96.5) < 0.01 and lim == 80

    # Spot camera inside section still overrides section allowance
    adasis_cam = dict(adasis_sec, cam_speed_kph=80, cam_dist_m=200.0, cam_kind=0)
    tgt2, lim2, _dist2, _first2, ctype2, src2 = sl._get_max_speed_from_adasis(adasis_cam, 95.0, True)
    assert src2 == "ADASIS" and ctype2 == 1 and tgt2 < 96.5 and lim2 == 80

    # 0x380 school zone returns 30 km/h on non-highway
    sl._get_stock_adasis = lambda: {"link_class": 5, "speed_limit_kph": 50, "school_zone_380": True}
    sl._is_external_active = lambda: False
    assert sl.get_road_limit_speed() == 30

  def test_carstate_burst_ordering_bus1_380_and_1ea_lane(self):
    from opendbc.can import CANParser
    from opendbc.car import Bus, structs
    from opendbc.car.hyundai.carstate import CarState
    from opendbc.car.hyundai.interface import CarInterface
    from opendbc.car.hyundai.values import CAR

    CP = CarInterface.get_non_essential_params(CAR.KIA_EV4)
    CS = CarState(CP)
    parsers = CS.get_can_parsers(CP)
    assert Bus.alt in parsers
    cp, cp_cam, cp_alt = parsers[Bus.pt], parsers[Bus.cam], parsers[Bus.alt]

    # First call registers raw taps (including burst-preserving Bus 0 + Bus 1 0x380)
    ret = structs.CarState()
    ret.vEgo = 15.0
    CS._update_ev4_adas_navi(cp, cp_cam, ret, cp_alt=cp_alt)
    assert cp_alt.can_valid is True and cp_alt.bus_timeout is False

    # Deliver simultaneous burst on Bus 0: 0x09A before 0x099 at equal timestamp, then another 0x09A later,
    # plus Bus 1 0x380 24B (0x10, 80 km/h) and Bus 2 0x1EA (lane 3/4)
    t1 = 1_000_000_000
    t2 = 1_050_000_000
    raw_1ea = bytearray(32)
    raw_1ea[15] = (3 << 4) | 4
    can_packets = [
      (t1, [
        (0x364, _pack_364(link_class=5, speed_limit=60), 0),
        (0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=4), 0),
        (0x09A, _pack_09a(offset=150, path_idx=8, angle_deg=-90.0), 0),
        (0x099, _pack_099(path_idx=8, route_state=1, seg_lanes=4), 0),
        (0x380, _pack_380(warn_code=0x10, speed_limit=80, size=24), 1),
        (0x1EA, bytes(raw_1ea), 2),
      ]),
      (t2, [
        (0x09A, _pack_09a(offset=145, path_idx=8, angle_deg=-90.0), 0),
        (0x206, _pack_206(lat=37.50, lon=127.00, heading_deg=180.0, speed_ms=15.0), 0),
      ]),
    ]
    for p in parsers.values():
      p.update(can_packets)
    # 0x1EA is a DBC message on cp_cam; ensure dat[0x1EA] is present for lane-pos decode
    cp_cam.dat[0x1EA] = bytes(raw_1ea)
    CS._update_ev4_adas_navi(cp, cp_cam, ret, cp_alt=cp_alt)

    assert cp_alt.can_valid is True and cp_alt.bus_timeout is False
    snap = CS._ev4_adas_navi.to_dict()
    assert snap["tsr"]["section_alert"] is True
    assert snap["tsr"]["section_limit_380"] == 80
    assert snap["lane_cam"]["lane_pos_label"] == "3/4차로"
    assert snap["adasis"]["map_lane_count"] == 4
    assert snap["gps"]["valid"] is True
    assert CS._ev4_adas_navi.navi_turn.path == 8
    assert len(CS._ev4_adas_navi.navi_turn.points) == 1

  def test_turzx_hud_ev4_navi_wiring_and_render(self):
    from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState, TurzxHudRenderer
    st = HudTelemetryState()
    st.onroad = True
    st.v_kph = 78.0
    st.set_kph = 80.0
    st.enabled = True
    st.gear = "D"
    st.apply_ev4_adas_navi({
      "adasis": {
        "available": True,
        "speed_limit_kph": 80,
        "road_type_label": "고속도로",
        "section_active": True,
        "section_speed_kph": 80,
        "section_dist_m": 650.0,
        "section_avg_kph": 74.2,
        "section_bank_s": 4.5,
        "section_allowance_kph": 92.0,
        "map_lane_count": 4,
      },
      "lane_cam": {
        "available": True,
        "left_style": "dashed",
        "right_style": "dashed",
        "current_lane": 2,
        "lane_count": 4,
        "lane_pos_valid": True,
        "lane_pos_label": "2/4차로",
      },
      "tbt": {
        "active": True,
        "direction": "roundabout",
        "label": "회전교차로",
        "dist_m": 120.0,
        "next_dist_m": 450.0,
        "mode": "stock",
        "turn_source": 1,
      },
      "gps": {
        "valid": True,
        "lat": 37.5665,
        "lon": 126.9780,
        "heading_deg": 90.0,
      },
      "tsr": {"available": False},
      "rear_radar": {},
      "chassis": {},
    })
    assert st.tbt_dist_m == 120
    assert st.tbt_next_dist_m == 450
    assert st.lane_pos_label == "2/4차로"
    assert st.adasis_section_avg_kph == 74
    assert st.gps_valid is True

    renderer = TurzxHudRenderer()
    img = renderer.render(st, {"page": 1, "theme": "dark", "auto_park_summary": False}, {}, None)
    assert img.size == (1920, 462)

  def test_ev4_speed_bump_triple_block_regressions(self):
    # Regression for 000000ac--4..7:
    # 1) Distant future 0x099 (offset=1669m, rc=3) must NOT overwrite current surface road_class=5
    # 2) Sparse 0x099 (>2.5s gap) must NOT expire active route_state=1
    # 3) Distant 1935m speed camera must NOT hide a close 122m speed bump
    mgr = Ev4AdasNaviManager()
    t = 100.0
    mgr.feed_frame(0, 0x364, _pack_364(link_class=5, speed_limit=30), now=t)
    mgr.feed_frame(0, 0x099, _pack_099(offset=0, path_idx=8, route_state=1, road_class=5), now=t)
    # Future arterial road 1669m ahead arrives on 0x099
    mgr.feed_frame(0, 0x099, _pack_099(offset=1669, path_idx=8, route_state=1, road_class=3), now=t + 0.5)
    assert mgr.adasis.road_class == 5

    # Advance 10s (past old 2.5s ADASIS_ROUTE_TIMEOUT_S) while keeping 0x364 alive
    t += 10.0
    mgr.feed_frame(0, 0x364, _pack_364(link_class=5, speed_limit=30), now=t)
    # Distant 70 km/h camera at 1935m (kind=0, spd_code=15 -> (15-1)*5=70)
    pval_cam = (15 << 4) | 0
    raw_cam = b"\x00" * 8 + (pval_cam | (1935 << 32) | (8 << 48) | (16 << 54)).to_bytes(8, "little") + b"\xff" * 8
    mgr.feed_frame(0, 0x093, raw_cam, now=t)
    # Close speed bump at 122m (pval=6)
    raw_bump = b"\x00" * 8 + (6 | (122 << 32) | (8 << 48) | (16 << 54)).to_bytes(8, "little") + b"\xff" * 8
    mgr.feed_frame(0, 0x093, raw_bump, now=t + 0.1)

    snap = mgr.to_dict(t + 0.2)["adasis"]
    assert snap["route_state"] == 1
    assert snap["road_class"] == 5
    assert snap["cam_speed_kph"] == 70
    assert abs(snap["cam_dist_m"] - 1935.0) < 1.0
    assert abs(snap["bump_dist_m"] - 122.0) < 1.0

    # Once vehicle actually travels 1650m into the future rc=3 segment, road_class promotes to 3
    for _ in range(165):
      t += 1.0
      mgr.update_vehicle_state(v_ego_ms=10.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, now=t)
    assert mgr.adasis.road_class == 3

  def test_ev4_09a_real_road_attr_sub_flags_and_highway_fork_tbt_fallback(self):
    # Regression for ev4_adas_navi.py:993 bit-shift bug:
    # Real Kia EV4 0x09A always sets STUB_ROAD_ATTR upper nibble = 0xA (e.g. 0xA9),
    # while STUB_SUB_PATH_FLAGS lives at bits 21..23 (0 for 0xA9 primary, 1 for 0x49 branch).
    mgr = Ev4AdasNaviManager()
    t = 200.0
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=4), now=t)
    mgr.feed_frame(0, 0x364, _pack_364(link_class=1, speed_limit=100), now=t)
    mgr.feed_frame(0, 0x099, _pack_099(offset=900, path_idx=8, route_state=1, road_class=1, fow=3, seg_lanes=2), now=t)
    # Real EV4 road_attr=0xA9 (upper nibble 0xA, routed bit 3 = 1)
    p_chunk = (900 | (8 << 13) | (0 << 21) | (0xA9 << 24) | (0xA9 << 32) | (246 << 40) | (3 << 48) | (2 << 52)).to_bytes(8, "little")
    b_chunk = (900 | (8 << 13) | (1 << 21) | (0x49 << 24) | (0xA9 << 32) | (15 << 40) | (3 << 48) | (2 << 52)).to_bytes(8, "little")
    mgr.feed_frame(0, 0x09A, b"\x00" * 8 + p_chunk + b"\xff" * 8, now=t + 0.05)
    mgr.feed_frame(0, 0x09A, b"\x00" * 8 + b_chunk + b"\xff" * 8, now=t + 0.10)

    snap = mgr.to_dict(t + 0.2)
    assert len(mgr.adasis.fork_pairs) == 1
    assert snap["adasis"]["stub_exit_side"] == 1
    assert snap["tbt"]["active"] is True
    assert snap["tbt"]["mode"] == "adasis"
    assert snap["tbt"]["turn_source"] == 2
    assert snap["tbt"]["direction"] == "fork_left"
    assert snap["tbt"]["turn_info"] == 3
    assert abs(snap["tbt"]["dist_m"] - 900.0) < 1.0

    # Explicit 0x2A3 TBT still unconditionally overrides ADASIS highway fork fallback
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x42, side_street=0x0000, dist_u16=600), now=t + 0.3)
    snap2 = mgr.to_dict(t + 0.3)
    assert snap2["tbt"]["turn_source"] == 1
    assert snap2["tbt"]["direction"] == "fork_right"
    assert snap2["tbt"]["turn_info"] == 4

  def test_ev4_adasis_3x_burst_dedup_and_manager_fork_prep_lane_from_lane_cam(self):
    # Regression for real Kia EV4 CAN behavior (verified on 000000ac--9 and 0000003c--10):
    # 1) EV4 sends every 0x099 / 0x09A / 0x094 frame in a 3x redundancy burst (~40ms apart).
    #    Without deduplication, len(primaries)==3, len(seg_matches)==3, len(fork_pairs)==3, len(tapers)==3 break pairing.
    # 2) Ev4AdasNaviManager.to_dict() must read current_lane/lane_count from lane_cam (0x1EA b15), NOT rear_radar.
    mgr = Ev4AdasNaviManager()
    t = 300.0
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=4), now=t)
    mgr.feed_frame(0, 0x364, _pack_364(link_class=1, speed_limit=100), now=t)

    # 3x burst of 0x094 taper (ptype=16, pidx=8, v0=1, v1=8 -> lane=4, dist_raw=100 -> len=200m)
    taper_chunk = (1300 | (8 << 13) | (100 << 23) | (1 << 33) | (8 << 43) | (16 << 53)).to_bytes(8, "little")
    taper_frame = b"\x00" * 8 + taper_chunk + b"\xff" * 8
    for i in range(3):
      mgr.feed_frame(0, 0x094, taper_frame, now=t + i * 0.04)

    # 3x burst of 0x099 segment + 0x09A 0xA9 primary (offset=1500, left 2-of-4 mainline split)
    seg_frame = _pack_099(offset=1500, path_idx=8, route_state=1, road_class=1, fow=3, seg_lanes=2)
    p_chunk = (1500 | (8 << 13) | (0 << 21) | (0xA9 << 24) | (0xA9 << 32) | (246 << 40) | (3 << 48) | (2 << 52)).to_bytes(8, "little")
    p_frame = b"\x00" * 8 + p_chunk + b"\xff" * 8
    for i in range(3):
      mgr.feed_frame(0, 0x099, seg_frame, now=t + 0.20 + i * 0.04)
      mgr.feed_frame(0, 0x09A, p_frame, now=t + 0.21 + i * 0.04)

    # 3x burst of 0x09A 0x49 diverge branch ~0.50s later (offset=1494)
    b_chunk = (1494 | (8 << 13) | (1 << 21) | (0x49 << 24) | (0xA9 << 32) | (15 << 40) | (3 << 48) | (2 << 52)).to_bytes(8, "little")
    b_frame = b"\x00" * 8 + b_chunk + b"\xff" * 8
    for i in range(3):
      mgr.feed_frame(0, 0x09A, b_frame, now=t + 0.71 + i * 0.04)

    # Feed 0x1EA 32-byte frame with lane_pos = 2/4차로 (byte 15 = 0x24)
    raw_1ea = bytearray(32)
    raw_1ea[15] = (2 << 4) | 4
    mgr.feed_frame(0, 0x1EA, bytes(raw_1ea), now=t + 0.85)
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=110, range_avg=0, map_lanes=4), now=t + 0.85)
    mgr.feed_frame(0, 0x364, _pack_364(link_class=1, speed_limit=100), now=t + 0.85)

    assert len(mgr.adasis.fork_segments) == 1
    assert len(mgr.adasis.fork_legs) == 1
    assert len(mgr.adasis.fork_pairs) == 1
    assert mgr.adasis.fork_pairs[0]["selected"] is True
    assert len(mgr.adasis.fork_tapers) == 1

    # First snapshot latches _fork_lane_since; 0.30s later stable -> fork_prep_lane == 2 via lane_cam
    snap1 = mgr.to_dict(t + 0.90)
    assert snap1["tbt"]["active"] is True
    assert snap1["tbt"]["direction"] == "fork_left"
    assert snap1["tbt"]["turn_source"] == 2
    assert snap1["lane_cam"]["current_lane"] == 2
    assert snap1["lane_cam"]["lane_count"] == 4

    mgr.feed_frame(0, 0x1EA, bytes(raw_1ea), now=t + 1.20)
    snap2 = mgr.to_dict(t + 1.25)
    assert snap2["adasis"]["fork_prep_lane"] == 2

  def test_navi_turn_arterial_link_class_4_close_hold_and_in_intersection(self):
    mgr = Ev4AdasNaviManager()
    t = 400.0
    mgr.feed_frame(0, 0x364, _pack_364(link_class=4, speed_limit=60), now=t)
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=3), now=t)
    mgr.feed_frame(0, 0x099, _pack_099(path_idx=8, route_state=1, road_class=4), now=t)

    # Close-range right turn at 42m on arterial city road (link_class=4)
    t += 0.1
    mgr.feed_frame(0, 0x09A, _pack_09a(offset=42, path_idx=8, branch_type=0xA9, road_attr=8, angle_deg=90.0), now=t)
    # Still suppressed before 0.3s short close-range hold
    assert mgr.to_dict(t + 0.15)["tbt"]["active"] is False

    # Activates after 0.35s (< 1.0s far hold) on link_class=4
    t_eval = t + 0.35
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=3), now=t_eval)
    snap = mgr.to_dict(t_eval)
    assert snap["adasis"]["horizon_turn"]["active"] is True
    assert snap["tbt"]["active"] is True
    assert snap["tbt"]["turn_source"] == 2
    assert snap["tbt"]["mode"] == "adasis"
    assert snap["tbt"]["direction"] == "right"
    assert abs(snap["tbt"]["dist_m"] - 42.0) < 1.0
    assert abs(snap["tbt"]["raw_dist_m"] - 42.0) < 1.0
    assert snap["tbt"]["in_intersection"] is False

    # Minor CAN burst timestamp jitter (now < last_time by 0.05s / 1.0s) must NOT wipe path/points
    mgr.feed_frame(0, 0x09A, _pack_09a(offset=42, path_idx=8, branch_type=0xA9, road_attr=8, angle_deg=90.0), now=t_eval - 0.05)
    assert mgr.navi_turn.path == 8 and len(mgr.navi_turn.points) == 1
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=3), now=t_eval - 1.0)
    assert mgr.to_dict(t_eval - 0.9)["tbt"]["active"] is True

    # Seed odometry clock at t_eval, then advance 50m realistically (5 x 1.0s @ 10 m/s) -> remaining -8m
    t_in = t_eval
    mgr.update_vehicle_state(v_ego_ms=10.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, now=t_eval)
    for step in range(1, 6):
      t_in = t_eval + float(step)
      mgr.update_vehicle_state(v_ego_ms=10.0, left_blinker=False, right_blinker=False, left_bsd_oem=False, right_bsd_oem=False, now=t_in)
      mgr.feed_frame(0, 0x364, _pack_364(link_class=4, speed_limit=60), now=t_in)
      mgr.feed_frame(0, 0x363, _pack_363(pos_offset=100 + step * 10, range_avg=0, map_lanes=3), now=t_in)
    snap_in = mgr.to_dict(t_in)
    assert snap_in["tbt"]["active"] is True
    assert snap_in["tbt"]["turn_source"] == 2
    assert snap_in["tbt"]["direction"] == "right"
    assert snap_in["tbt"]["dist_m"] == 0.0
    assert abs(snap_in["tbt"]["raw_dist_m"] - (-8.0)) < 1.0
    assert snap_in["tbt"]["in_intersection"] is True

    # Genuine large clock rewind (> 2.5s) still resets navi_turn cleanly
    mgr.navi_turn.evaluate(t_in - 3.5, mgr.adasis.total_dist_m, live=True, link_class=4, tbt_present=False)
    assert mgr.navi_turn.path is None and len(mgr.navi_turn.points) == 0

  def test_navi_turn_angled_40deg_consecutive_41m_blocks_and_rs2_close_hold(self):
    # 1) Real EV4 00000101 seg 40: routed 40.8 deg right turn at 1995m must be accepted (>=35 deg)
    mgr = Ev4AdasNaviManager()
    t = 500.0
    mgr.feed_frame(0, 0x364, _pack_364(link_class=5, speed_limit=60), now=t)
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=3), now=t)
    mgr.feed_frame(0, 0x099, _pack_099(path_idx=8, route_state=1, road_class=5), now=t)
    mgr.feed_frame(0, 0x09A, _pack_09a(offset=1995, path_idx=8, branch_type=0xA9, road_attr=0xAD, angle_deg=40.8), now=t + 0.1)
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=3), now=t + 1.3)
    s40 = mgr.to_dict(t + 1.3)["tbt"]
    assert s40["active"] is True and s40["direction"] == "right" and abs(s40["dist_m"] - 1995.0) < 1.0

    # 2) Real EV4 00000101 seg 56: two consecutive right turns 41.5m apart must NOT cancel each other
    mgr2 = Ev4AdasNaviManager()
    t2 = 600.0
    mgr2.feed_frame(0, 0x364, _pack_364(link_class=0, speed_limit=40), now=t2)
    mgr2.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=2), now=t2)
    mgr2.feed_frame(0, 0x099, _pack_099(path_idx=8, route_state=1, road_class=5), now=t2)
    mgr2.feed_frame(0, 0x09A, _pack_09a(offset=1956, path_idx=8, branch_type=0xA9, road_attr=0xAD, angle_deg=87.2), now=t2 + 0.1)
    mgr2.feed_frame(0, 0x09A, _pack_09a(offset=1998, path_idx=8, branch_type=0xA9, road_attr=0xAE, angle_deg=90.0), now=t2 + 0.2)
    mgr2.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=2), now=t2 + 1.4)
    s56 = mgr2.to_dict(t2 + 1.4)["tbt"]
    assert s56["active"] is True and s56["direction"] == "right" and abs(s56["dist_m"] - 1956.0) < 1.0

    # 3) Real EV4 00000101 seg 60: imminent turn (32m) holds briefly across transient rs=2 re-anchor,
    #    but clears immediately on explicit route cancel (rs=0).
    mgr3 = Ev4AdasNaviManager()
    t3 = 700.0
    mgr3.feed_frame(0, 0x364, _pack_364(link_class=5, speed_limit=50), now=t3)
    mgr3.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=2), now=t3)
    mgr3.feed_frame(0, 0x099, _pack_099(path_idx=8, route_state=1, road_class=5), now=t3)
    mgr3.feed_frame(0, 0x09A, _pack_09a(offset=32, path_idx=8, branch_type=0xA9, road_attr=0xAD, angle_deg=-90.0), now=t3 + 0.1)
    mgr3.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=2), now=t3 + 0.5)
    assert mgr3.to_dict(t3 + 0.5)["tbt"]["active"] is True
    # Transient rs=2 re-anchor at t3+0.6 -> still active at t3+1.5
    mgr3.feed_frame(0, 0x099, _pack_099(path_idx=0, route_state=2, road_class=5), now=t3 + 0.6)
    mgr3.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=0, map_lanes=2), now=t3 + 1.5)
    s_hold = mgr3.to_dict(t3 + 1.5)["tbt"]
    assert s_hold["active"] is True and s_hold["direction"] == "left"
    # Explicit route cancel (rs=0) clears immediately
    mgr3.feed_frame(0, 0x099, _pack_099(path_idx=8, route_state=0, road_class=5), now=t3 + 1.7)
    assert mgr3.to_dict(t3 + 1.7)["tbt"]["active"] is False
