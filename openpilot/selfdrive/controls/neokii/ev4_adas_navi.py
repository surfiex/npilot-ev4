from __future__ import annotations

import json
import math
import os
import struct
import time
from typing import Any

EV4_NAVI_BUS0_ADDRS = (0x093, 0x094, 0x098, 0x099, 0x09A, 0x206, 0x2A3, 0x363, 0x364)
EV4_MULTI_RADAR_BUS1_ADDRS = tuple(range(0x3A5, 0x3C5)) + tuple(range(0x235, 0x249))
EV4_NAVI_BUS1_ADDRS = (0x360, 0x361, 0x362, 0x363, 0x364, 0x380) + EV4_MULTI_RADAR_BUS1_ADDRS
EV4_STOCK_LANE_GEOM_ADDRS = (0x360, 0x361, 0x362, 0x363, 0x364)
LANE_HEADING_UNAVAILABLE = 4094
STOCK_LANE_GEOM_MAX_AGE_S = 0.6

try:
  from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum as _hkg_can_fd_checksum
except Exception:
  _hkg_can_fd_checksum = None
EV4_EXTRA_BUS0_ADDRS = (0x04A, 0x060, 0x0A0, 0x175, 0x1B5, 0x1FA, 0x2BA, 0x3D7)
EV4_RADAR_BUS2_ADDRS = (0x1EA, 0x161, 0x162, 0x1BA, 0x1E5)
EV4_ADAS_NAVI_SHM_PATH = "/dev/shm/ev4_adas_navi.json"

# Front-corner adjacent vehicle auto lane change safety guard thresholds (0x1EA LF/RF)
# Calibrated against full-day EV4 logs (0000052c): require valid adjacent-lane lateral offset (1.5..4.2m)
# and close side-bumper range (1.0..9.0m) to eliminate lat=0.0 guardrail ghosts and distant 12..18m next-lane cars.
FRONT_CORNER_BLOCK_MIN_DIST_M = 1.0
FRONT_CORNER_BLOCK_MAX_DIST_M = 9.0
FRONT_CORNER_BLOCK_MIN_LAT_M = 1.5
FRONT_CORNER_BLOCK_MAX_LAT_M = 4.2
FRONT_CORNER_HOLD_S = 0.4

ADASIS_ROAD_TYPE_MAP: dict[int, str] = {
  1: "고속도로",
  2: "IC·JC 램프",
  3: "자동차전용",
  4: "간선도로",
}

# 4-wheel front-vs-rear axle slip detection thresholds (0x0A0 + 0x060 + 0x1FA)
# Calibrated against real Kia EV4 dry driving & sharp corners (max dry straight p99=1.46%, sharp corner spike <=4.6%).
SLIP_MIN_SPEED_KPH = 15.0
SLIP_STRAIGHT_PCT = 6.0      # Front-vs-rear axle diff >= 6.0% when |steer| < 25 deg
SLIP_CORNER_PCT = 8.5        # Higher threshold during sharp cornering
SLIP_SUSTAIN_S = 0.25        # Must persist >= 0.25s to reject 1-frame road bumps
SLIP_LATCH_HOLD_S = 5.0      # Hold warning & conservative curve speed for 5.0s after slip clears
WIPER_WET_HOLD_S = 20.0      # Hold wet-road weather flag for 20s across intermittent wiper sweeps

# Verified 0x161 CCNC_0x161 lane-line code -> canonical lane style
# Validated against 4,800+ real Kia EV4 frames (0x161@b2 vs 0x362@b1 & 0x1EA 1/2·2/2·2/3 lane pos):
#   2 = white solid, 6 = green solid, 4 = orange solid, 8 = white dashed, 10 = green dashed
CCNC_LANE_STYLE_MAP: dict[int, str] = {
  2: "solid_white",
  4: "solid_white",
  6: "solid_white",
  8: "dashed",
  10: "dashed",
}

# Verified 0x1FA ISLA_AddtnlSign / 0x162 SIGNS -> Korean HUD label
TSR_AUX_SIGN_MAP: dict[int, str] = {
  1: "보행자주의",
  2: "어린이보호",
  8: "일시정지",
  9: "양보",
  16: "추월금지",
  19: "진입금지",
  24: "회전교차로",
  26: "우측커브",
  27: "좌측커브",
  28: "굽은도로",
  29: "굽은도로",
}

TSR_WEATHER_MAP: dict[int, str] = {
  1: "우천주의",
  2: "결빙·적설",
  3: "우천·적설",
}

# Empirical Kia EV4 rear corner radar saturation thresholds:
# LR_DETECT_DISTANCE plateaus at 25.0 m (raw 250), RR_DETECT_DISTANCE plateaus at 24.9 m (raw 249).
REAR_SATURATION_M = 24.9
REAR_NEAR_BLOCK_M = 20.0
REAR_FAR_HOLD_S = 0.45
REAR_RECEDE_RELEASE_S = 5.0

# ADASIS constants (Hyundai/Kia CAN-FD ccNC verified on EV4)
ADASIS_MAX_EVENT_DIST_M = 2500.0
ADASIS_CURVE_RADIUS_SCALE = 4.4
ADASIS_CURVE_TARGET_LAT_ACCEL = 1.9
ADASIS_CURVE_DECEL_RATE = 1.2
ADASIS_CURVE_CONTROL_END_S = 1.5
ADASIS_ALLOWED_LINK_CLASSES = (1, 2)  # Freeway and IC/JC ramp
ADASIS_RAMP_FRWINFO_VALUES = (1, 2, 3, 4)
ADASIS_CAMERA_KINDS = (0, 1, 2, 3)    # 0=fixed, 1=signal+speed, 2=box, 3=mobile_zone
ADASIS_REAR_CAMERA_FLAG = 0x321       # (pval >> 9) == 0x321 -> rear-facing camera
ADASIS_SATURATED_OFFSET_M = 1985.0    # ~2 km horizon saturation clamp
ADASIS_WARNING_LEAD_M_PER_KPH = 6.1   # EV4/HKG empirical warning start (~6.1 m per km/h)
ADASIS_CAMERA_MATCH_MARGIN_M = 180.0
ADASIS_ROUTE_TIMEOUT_S = 300.0
ADASIS_ROAD_CLASS_IMMEDIATE_OFFSET_M = 120.0
ADASIS_ROAD_CLASS_PROMOTE_MARGIN_M = 50.0
ADASIS_BUMP_RECONFIRM_DELTA_M = 15.0
ADASIS_BUMP_MAX_ROAD_LIMIT_KPH = 60   # >= 60 km/h arterial roads must not accept phantom 30 km/h bumps
ADASIS_SECTION_DIST_SCALE = 20.0
ADASIS_RANGE_AVG_MAX_SPEED = 509       # Rejects 510 (0x1FE boot invalid) and 511 (0x1FF)
ADASIS_CONTROLLED_ACCESS_LINK_CLASSES = (1, 2, 3)

# EV4 A-CAN 0x380 (Bus 1, 24 bytes): byte 10 == 0x10 exact section-enforcement alert (~5s pulse),
# byte 12 == cluster speed limit (30 km/h school zone holds through up to 4s dropouts).
EV4_NAVI_STATUS_SECTION_ALERT = 0x10
EV4_NAVI_SCHOOL_ZONE_HOLD_S = 4.5
EV4_SECTION_EARLY_EXIT_MARGIN_M = 150.0
EV4_SECTION_END_DEBOUNCE_S = 3.0
EV4_SECTION_SPEND_HORIZON_M = 1000.0
EV4_SECTION_MIN_HORIZON_M = 250.0
EV4_SECTION_MIN_BANK_S = 0.2
EV4_SECTION_MAX_ALLOWANCE_KPH = 250.0

# Empirical Kia EV4 0x2A3 TBT rounding & transition constants (ported from carrot PR #610)
TBT_TIMEOUT_S = 2.0
TBT_STOCK_KM_BIAS_M = 25.0
TBT_STOCK_100M_BIAS_M = 50.0
TBT_STOCK_100M_LAG_S = 0.6
TBT_STOCK_100M_MIN_BIAS_M = 30.0
TBT_STOCK_10M_BIAS_M = 4.5
TBT_CARPLAY_STALE_MIN_M = 60.0
TBT_CARPLAY_TRANSITION_DIST_M = 100.0
TBT_CARPLAY_TRANSITION_CONFIRM_S = 0.15
TBT_INACTIVE_TYPES = (0x00, 0x02, 0x03, 0x08, 0x09)
TBT_STOCK_ROUNDABOUT_TYPES = (0x60, 0x69)
TBT_CARPLAY_ROUNDABOUT_TYPES = (0x44, 0x45, 0x66)
TBT_ROUNDABOUT_LINK_CLASS = 6
TBT_ROUNDABOUT_ENTRY_MAX_M = 35.0
TBT_ROUNDABOUT_EXIT_MAX_M = 60.0
TBT_ROUNDABOUT_NEW_TURN_JUMP_M = 20.0
TBT_ROUTE_EXIT_TURN_INFOS = (1, 2, 3, 4)

# CAN-FD Vehicle GPS (0x206, 32 bytes, Bus 0)
CANFD_GPS_COORD_SCALE = 180.0 / (1 << 31)
CANFD_GPS_HEADING_SCALE = 360.0 / 65536.0
CANFD_GPS_INVALID_INT32 = (-1, 0x7FFFFFFF, -0x80000000)
CANFD_GPS_TIMEOUT_S = 2.5

# Verified EV4 0x2A3 TBT display codes (Stock Navi + CarPlay fallback map)
TBT_CODE_MAP: dict[int, tuple[str, str, int]] = {
  0x46: ("좌회전", "left", 1),
  0x47: ("좌측 방향", "fork_left", 3),
  0x43: ("우회전", "right", 2),
  0x63: ("우회전(연속)", "right", 2),
  0x48: ("유턴", "uturn", 7),
  0x41: ("좌측 분기", "fork_left", 3),
  0x42: ("우측 분기", "fork_right", 4),
  0x51: ("고가 옆길 분기", "fork_right", 4),
  0xA1: ("우측 진입", "fork_right", 4),
  0xA4: ("우측 출구", "fork_right", 4),
  0x11: ("우측 출구", "fork_right", 4),
  0x93: ("우측 진출", "fork_right", 4),      # CarPlay exit / IC loop
  0x95: ("곡선 램프", "fork_right", 4),      # CarPlay entry / curve ramp
  0x60: ("회전교차로", "roundabout", 10),
  0x69: ("회전교차로", "roundabout", 10),
  0x44: ("회전교차로(우)", "roundabout", 10),
  0x45: ("회전교차로(좌)", "roundabout", 10),
  0x66: ("회전교차로(직)", "roundabout", 10),
  0xB2: ("톨게이트", "toll", 6),
  0x30: ("톨게이트", "toll", 6),
  0x54: ("직진(고가)", "straight", 9),
  0x58: ("직진(지하)", "straight", 9),
  0x5B: ("직진(옆길)", "straight", 9),
  0x4C: ("직진(터널)", "straight", 9),
  0xB7: ("직진(본선)", "straight", 9),
  0x2E: ("직진(고가)", "straight", 9),
  0x2C: ("직진(옆길)", "straight", 9),
  0x73: ("경유지 접근", "straight", 9),
  0x77: ("경유지 접근", "straight", 9),
  0x70: ("목적지 접근", "dest", 8),
  0x72: ("목적지 접근", "dest", 8),
  0x03: ("목적지 도착", "dest", 8),
  0x08: ("안내 종료", "none", 0),
  0x02: ("경로 이탈", "reroute", 0),
  0x09: ("경로 재탐색", "reroute", 0),
}

_SHM_CACHE_PATH: str | None = None
_SHM_CACHE_MTIME: float | None = None
_SHM_CACHE_DATA: dict[str, Any] | None = None


def _is_ff_padding(chunk: bytes) -> bool:
  return all(b == 0xFF for b in chunk)


def _extract_be_uint(dat: bytes, start_bit: int, length: int) -> int:
  """Extract Motorola (big-endian, DBC @0+) unsigned integer matching opendbc CANParser."""
  val = 0
  byte_idx = start_bit // 8
  bit_in_byte = start_bit % 8
  for _ in range(length):
    if 0 <= byte_idx < len(dat):
      bit = (dat[byte_idx] >> bit_in_byte) & 1
    else:
      bit = 0
    val = (val << 1) | bit
    if bit_in_byte == 0:
      byte_idx += 1
      bit_in_byte = 7
    else:
      bit_in_byte -= 1
  return val


class _SideRearState:
  """Tracks one rear corner radar side (left or right): closing speed, TTC, and approaching vs receding."""

  def __init__(self) -> None:
    self.dist_m: float = 0.0
    self.oem_bsd: bool = False
    self.front_bsd: bool = False
    self.far_approach: bool = False
    self.receding: bool = False
    self.closing_ms: float = 0.0       # >0 means rear car closing toward ego; <0 means receding
    self.rear_ttc_s: float = 99.0
    self.prev_dist_m: float = 0.0
    self.prev_meas_mono: float = 0.0
    self.sat_start_mono: float = 0.0
    self.last_far_mono: float = 0.0
    self.last_rx_mono: float = 0.0

  def update(self, dist_m: float, now: float) -> None:
    d = round(max(0.0, float(dist_m)), 1)
    prev = self.prev_dist_m
    dt = (now - self.prev_meas_mono) if self.prev_meas_mono > 0.0 else 0.0
    self.dist_m = d
    self.last_rx_mono = now

    if d >= REAR_SATURATION_M:
      if prev < REAR_SATURATION_M:
        self.sat_start_mono = now
        if prev <= 0.05:
          # Entered saturation directly from clear (0.0 -> 24.9/25.0m): new far-rear approaching vehicle
          self.far_approach = True
          self.receding = False
          self.last_far_mono = now
        else:
          # Moved outward from measured near/mid gap (<24.9m -> 24.9/25.0m): overtaken car receding behind ego
          self.far_approach = False
          self.receding = True
      else:
        if self.far_approach:
          self.last_far_mono = now
        elif self.receding and (now - self.sat_start_mono) >= REAR_RECEDE_RELEASE_S:
          # Still locked in saturation after long receding window -> treat conservatively as far follower
          self.receding = False
          self.far_approach = True
          self.last_far_mono = now
      self.closing_ms *= 0.6
      self.rear_ttc_s = 99.0
      self.prev_meas_mono = 0.0
    elif d > 0.05:
      # Measured 0.1 .. 24.8 m range: estimate EMA closing speed (m/s) & TTC
      self.far_approach = False
      self.sat_start_mono = 0.0
      if 0.05 < prev < REAR_SATURATION_M and 0.015 <= dt <= 0.50 and abs(d - prev) <= 6.0:
        inst_close = (prev - d) / dt  # positive when gap shrinks (rear car faster than ego)
        inst_close = max(-25.0, min(35.0, inst_close))
        self.closing_ms = 0.65 * self.closing_ms + 0.35 * inst_close
      else:
        self.closing_ms = 0.0
      self.prev_meas_mono = now
      self.receding = bool(self.closing_ms <= -1.0 and d >= 7.0)
      self.rear_ttc_s = round(d / self.closing_ms, 2) if self.closing_ms > 0.5 else 99.0
    else:
      # Clear (0.0 m) - keep brief hold on far_approach against 1-2 dropped frames
      self.receding = False
      self.sat_start_mono = 0.0
      self.closing_ms = 0.0
      self.rear_ttc_s = 99.0
      self.prev_meas_mono = 0.0
      if self.far_approach and (now - self.last_far_mono) > REAR_FAR_HOLD_S:
        self.far_approach = False

    self.prev_dist_m = d

  def is_far_approach_active(self, now: float) -> bool:
    if self.last_rx_mono <= 0.0 or (now - self.last_rx_mono) > 1.0:
      return False
    return bool(self.far_approach and not self.receding)

  def to_dict(self, now: float) -> dict[str, Any]:
    fresh = self.last_rx_mono > 0.0 and (now - self.last_rx_mono) <= 1.0
    return {
      "dist_m": round(self.dist_m, 1) if fresh else 0.0,
      "saturated": bool(fresh and self.dist_m >= REAR_SATURATION_M),
      "far_approach": self.is_far_approach_active(now),
      "receding": bool(fresh and self.receding),
      "closing_ms": round(self.closing_ms, 2) if fresh else 0.0,
      "rear_ttc_s": round(self.rear_ttc_s, 2) if fresh else 99.0,
      "oem_bsd": bool(self.oem_bsd or self.front_bsd),
    }


class Ev4RearRadarTracker:
  """Combines 0x1EA, 0x162, 0x1BA, and 0x1E5 for EV4 rear (25~88m) & front-corner (0x1EA LF/RF) detection."""

  def __init__(self) -> None:
    self.left = _SideRearState()
    self.right = _SideRearState()
    self._lr_1ea: float = 0.0
    self._rr_1ea: float = 0.0
    self._lr_162: float = 0.0
    self._rr_162: float = 0.0
    self._ts_1ea: float = 0.0
    self._ts_162: float = 0.0
    self._ts_1e5: float = 0.0
    # Front-corner radar (0x1EA LF/RF_DETECT, DISTANCE, LATERAL)
    self._lf_detect: int = 0
    self._lf_dist_m: float = 0.0
    self._lf_lat_m: float = 0.0
    self._lf_block_until: float = 0.0
    self._rf_detect: int = 0
    self._rf_dist_m: float = 0.0
    self._rf_lat_m: float = 0.0
    self._rf_block_until: float = 0.0
    # Close-range (1.0..6.2m) 0x1EA front-corner cut-in kinematics per side:
    # [peak_lat, prev_lat, prev_dist, v_in_ema, d_rate_ema, inward_streak, last_t]
    self._lf_fc_hist: list[float] | None = None
    self._rf_fc_hist: list[float] | None = None
    self._fc_cutin_latch_until: float = 0.0
    self._fc_cutin_latch_data: dict[str, Any] | None = None

  @staticmethod
  def _front_corner_blocks(detect: int, dist_m: float, lat_m: float) -> bool:
    if detect <= 0:
      return False
    return (
      FRONT_CORNER_BLOCK_MIN_DIST_M <= dist_m <= FRONT_CORNER_BLOCK_MAX_DIST_M
      and FRONT_CORNER_BLOCK_MIN_LAT_M <= lat_m <= FRONT_CORNER_BLOCK_MAX_LAT_M
    )

  @staticmethod
  def _step_fc_hist(
    hist: list[float] | None,
    det: int,
    dist_m: float,
    lat_m: float,
    now: float,
  ) -> list[float] | None:
    # Require positive detect, bumper range 1.0..6.5m, and valid non-zero lateral (lat_m==0 is guardrail clutter)
    if det <= 0 or not (1.0 <= dist_m <= 6.5 and 0.9 <= lat_m <= 4.2):
      return None
    if hist is None:
      return [lat_m, lat_m, dist_m, 0.0, 0.0, 0.0, now]
    dt = now - hist[6]
    if not (0.015 <= dt <= 0.45) or abs(dist_m - hist[2]) > 2.5 or abs(lat_m - hist[1]) > 1.5:
      return [lat_m, lat_m, dist_m, 0.0, 0.0, 0.0, now]
    inst_vin = max(-4.0, min(4.0, (hist[1] - lat_m) / dt))
    inst_dr = max(-15.0, min(15.0, (dist_m - hist[2]) / dt))
    v_in = 0.60 * hist[3] + 0.40 * inst_vin
    d_rate = 0.65 * hist[4] + 0.35 * inst_dr
    if v_in >= 0.30:
      peak_lat = max(hist[0], lat_m)
      in_strk = min(50.0, hist[5] + 1.0)
    elif v_in <= -0.25:
      decay = min(1.0, dt / 0.40)
      peak_lat = max(lat_m, hist[0] + (lat_m - hist[0]) * decay)
      in_strk = 0.0
    else:
      decay = min(1.0, dt / 1.8)
      peak_lat = max(lat_m, hist[0] + (lat_m - hist[0]) * decay)
      in_strk = max(0.0, hist[5] - 0.5)
    return [peak_lat, lat_m, dist_m, v_in, d_rate, in_strk, now]

  def _update_front_corner(
    self,
    lf_det: int, lf_dist: float, lf_lat: float,
    rf_det: int, rf_dist: float, rf_lat: float,
    now: float,
  ) -> None:
    self._lf_detect = int(lf_det)
    self._lf_dist_m = round(max(0.0, float(lf_dist)), 1)
    self._lf_lat_m = round(max(0.0, float(lf_lat)), 1)
    if self._front_corner_blocks(self._lf_detect, self._lf_dist_m, self._lf_lat_m):
      self._lf_block_until = now + FRONT_CORNER_HOLD_S
    self._lf_fc_hist = self._step_fc_hist(self._lf_fc_hist, self._lf_detect, self._lf_dist_m, self._lf_lat_m, now)

    self._rf_detect = int(rf_det)
    self._rf_dist_m = round(max(0.0, float(rf_dist)), 1)
    self._rf_lat_m = round(max(0.0, float(rf_lat)), 1)
    if self._front_corner_blocks(self._rf_detect, self._rf_dist_m, self._rf_lat_m):
      self._rf_block_until = now + FRONT_CORNER_HOLD_S
    self._rf_fc_hist = self._step_fc_hist(self._rf_fc_hist, self._rf_detect, self._rf_dist_m, self._rf_lat_m, now)

  def evaluate_front_corner_cutin(
    self,
    now: float,
    *,
    v_ego_ms: float,
    steer_deg: float,
    curv: float,
    left_blinker: bool,
    right_blinker: bool,
  ) -> dict[str, Any] | None:
    fresh_1ea = self._ts_1ea > 0.0 and (now - self._ts_1ea) <= 0.5
    allow = bool(
      fresh_1ea
      and v_ego_ms >= 3.3
      and abs(steer_deg) <= 18.0
      and abs(curv) <= 0.0040
      and not left_blinker
      and not right_blinker
    )
    if not allow:
      self._fc_cutin_latch_data = None
      self._fc_cutin_latch_until = 0.0
      return None

    best: dict[str, Any] | None = None
    for side, det, dist_m, lat_m, hist in (
      ("left", self._lf_detect, self._lf_dist_m, self._lf_lat_m, self._lf_fc_hist),
      ("right", self._rf_detect, self._rf_dist_m, self._rf_lat_m, self._rf_fc_hist),
    ):
      if hist is None or det <= 0 or (now - hist[6]) > 0.45:
        continue
      peak_lat, _prev_lat, _prev_d, v_in, d_rate, in_strk, _ts = hist
      travel = peak_lat - lat_m
      # Reject rapid overtaking pass-by (d_rate < -2.5 m/s) and stationary roadside objects (v_abs < 1.5 m/s)
      v_abs = v_ego_ms + d_rate
      if (
        1.0 <= dist_m <= 6.2
        and 1.0 <= lat_m <= 2.35
        and in_strk >= 3.0
        and travel >= 0.45
        and v_in >= 0.55
        and d_rate >= -2.5
        and v_abs >= 1.5
      ):
        if best is None or dist_m < float(best["dist_m"]):
          y_signed = lat_m if side == "left" else -lat_m
          ttc_s = round(dist_m / max(0.1, -d_rate), 1) if d_rate < -0.3 else 99.0
          best = {
            "active": True,
            "alert": True,
            "stage": "entering",
            "side": side,
            "dist_m": round(dist_m, 1),
            "v_rel_ms": round(d_rate, 2),
            "v_abs_ms": round(max(0.0, v_abs), 2),
            "v_kph": round(max(0.0, v_abs * 3.6), 1),
            "y_lat_m": round(y_signed, 2),
            "v_inward_ms": round(v_in, 2),
            "ttc_s": ttc_s,
            "source": "front_corner_1ea",
          }

    if best is not None:
      self._fc_cutin_latch_data = best
      self._fc_cutin_latch_until = now + 0.25
      return best
    if self._fc_cutin_latch_data is not None and now <= self._fc_cutin_latch_until:
      return dict(self._fc_cutin_latch_data)
    self._fc_cutin_latch_data = None
    self._fc_cutin_latch_until = 0.0
    return None

  @staticmethod
  def _combine_dist(d_a: float, fresh_a: bool, d_b: float, fresh_b: bool) -> float:
    vals = []
    if fresh_a and d_a > 0.05:
      vals.append(d_a)
    if fresh_b and d_b > 0.05:
      vals.append(d_b)
    if not vals:
      return 0.0
    # Prefer measured (<24.9m) distance over saturated (>=24.9m) when two sources disagree
    measured = [v for v in vals if v < REAR_SATURATION_M]
    return min(measured) if measured else max(vals)

  def _recompute(self, now: float) -> None:
    fa = (now - self._ts_1ea) <= 0.5
    fb = (now - self._ts_162) <= 0.5
    if not fa and not fb:
      return
    ld = self._combine_dist(self._lr_1ea, fa, self._lr_162, fb)
    rd = self._combine_dist(self._rr_1ea, fa, self._rr_162, fb)
    self.left.update(ld, now)
    self.right.update(rd, now)

  def update_oem_bsd(self, left_bsd: bool, right_bsd: bool) -> None:
    self.left.oem_bsd = bool(left_bsd)
    self.right.oem_bsd = bool(right_bsd)

  def update_from_decoded(
    self,
    *,
    lr_1ea: float | None = None,
    rr_1ea: float | None = None,
    lr_162: float | None = None,
    rr_162: float | None = None,
    lf_detect: int | None = None,
    lf_dist_m: float | None = None,
    lf_lat_m: float | None = None,
    rf_detect: int | None = None,
    rf_dist_m: float | None = None,
    rf_lat_m: float | None = None,
    now: float | None = None,
  ) -> None:
    t = time.monotonic() if now is None else float(now)
    if lr_1ea is not None and rr_1ea is not None:
      self._lr_1ea = max(0.0, float(lr_1ea))
      self._rr_1ea = max(0.0, float(rr_1ea))
      self._ts_1ea = t
    if lf_detect is not None and rf_detect is not None:
      self._update_front_corner(
        int(lf_detect),
        float(lf_dist_m or 0.0),
        float(lf_lat_m or 0.0),
        int(rf_detect),
        float(rf_dist_m or 0.0),
        float(rf_lat_m or 0.0),
        t,
      )
      self._ts_1ea = t
    if lr_162 is not None and rr_162 is not None:
      self._lr_162 = max(0.0, float(lr_162))
      self._rr_162 = max(0.0, float(rr_162))
      self._ts_162 = t
    self._recompute(t)

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    if src not in (0, 2):
      return False
    t = time.monotonic() if now is None else float(now)
    n = len(dat)
    if addr == 0x1EA and n >= 24:
      val = int.from_bytes(dat[:24], "little")
      self._lr_1ea = ((val >> 139) & 0xFF) * 0.1
      self._rr_1ea = ((val >> 163) & 0xFF) * 0.1
      lf_dist = ((val >> 46) & 0x7FF) * 0.1
      rf_dist = ((val >> 75) & 0x7FF) * 0.1
      lf_lat = _extract_be_uint(dat, 70, 7) * 0.1
      lf_det = _extract_be_uint(dat, 74, 3)
      rf_lat = _extract_be_uint(dat, 94, 7) * 0.1
      rf_det = _extract_be_uint(dat, 98, 3)
      self._update_front_corner(lf_det, lf_dist, lf_lat, rf_det, rf_dist, rf_lat, t)
      self._ts_1ea = t
      self._recompute(t)
      return True
    if addr == 0x162 and n >= 26:
      # LEAD_LEFT_REAR_DISTANCE: 175|8@0+ (byte 21), LEAD_RIGHT_REAR_DISTANCE: 197|8@1+
      val = int.from_bytes(dat[:26], "little")
      self._lr_162 = dat[21] * 0.1
      self._rr_162 = ((val >> 197) & 0xFF) * 0.1
      self._ts_162 = t
      self._recompute(t)
      return True
    if addr == 0x1E5 and n >= 14:
      # BLINDSPOTS_FRONT_CORNER_1: INDICATOR_LEFT 108|1@0+ (byte 13 bit 4), INDICATOR_RIGHT 107|1@0+ (byte 13 bit 3)
      self.left.front_bsd = bool((dat[13] >> 4) & 0x1)
      self.right.front_bsd = bool((dat[13] >> 3) & 0x1)
      self._ts_1e5 = t
      return True
    return False

  @property
  def front_bsd_active(self) -> tuple[bool, bool]:
    now = time.monotonic()
    if self._ts_1e5 <= 0.0 or (now - self._ts_1e5) > 0.5:
      return False, False
    return self.left.front_bsd, self.right.front_bsd

  def to_dict(self, now: float) -> dict[str, Any]:
    fresh_1ea = self._ts_1ea > 0.0 and (now - self._ts_1ea) <= 1.0
    lf_blk = fresh_1ea and now < self._lf_block_until
    rf_blk = fresh_1ea and now < self._rf_block_until
    return {
      "left": self.left.to_dict(now),
      "right": self.right.to_dict(now),
      "front_left": {
        "detect": self._lf_detect if fresh_1ea else 0,
        "dist_m": self._lf_dist_m if fresh_1ea else 0.0,
        "lat_m": self._lf_lat_m if fresh_1ea else 0.0,
        "blocking": bool(lf_blk),
      },
      "front_right": {
        "detect": self._rf_detect if fresh_1ea else 0,
        "dist_m": self._rf_dist_m if fresh_1ea else 0.0,
        "lat_m": self._rf_lat_m if fresh_1ea else 0.0,
        "blocking": bool(rf_blk),
      },
      "available": (self._ts_1ea > 0.0 or self._ts_162 > 0.0),
    }


class Ev4AdasisDecoder:
  """Pure-Python decoder for verified Kia EV4 Bus 0 ADASIS & ccNC navigation frames."""

  def __init__(self) -> None:
    self.total_dist_m: float = 0.0
    self.last_rx_mono: float = 0.0
    self.last_364_mono: float = 0.0
    self.last_099_mono: float = 0.0

    # 0x364 HDA_INFO
    self.link_class: int = 0
    self.frw_info: int = 0
    self.speed_limit_kph: int = 0
    self.country_code: int = 0
    self.map_source: int = 0
    self.toll_exist: int = 0
    self.tunnel_exist: int = 0

    # 0x364 MapSource == 2 active vehicle camera warning state
    self.cam_status_speed: int = 0
    self.cam_status_target: float | None = None
    self.cam_status_event: dict[str, Any] | None = None

    # 0x363 POSITION (Bus 0, 16B)
    self.last_363_mono: float = 0.0
    self.pos_offset_m: int = 8191
    self.pos_path_index: int = 0
    self.pos_cyclic: int = 0
    self.pos_range_avg_raw: int = 511
    self.pos_range_avg_speed_kph: int = 0
    self.pos_map_frc: int = 0
    self.pos_map_fow: int = 0
    self.pos_map_speed_limit_kph: int = 0
    self.map_lane_count: int = 0

    # 0x099 SEGMENT
    self.route_state: int = 0
    self.path_index: int | None = None
    self.road_class: int = 0
    self.future_road_classes: list[tuple[float, int]] = []  # (target_dist_m, road_class) for distant >120 m segments
    self.segment_fow: int = 0
    self.segment_lane_count: int = 0

    # Active queues (distance anchored to self.total_dist_m)
    self.events: list[dict[str, Any]] = []        # camera / bump / school_zone from 0x093
    self.curves: list[dict[str, Any]] = []        # main curves from 0x094
    self.ramp_curves: list[dict[str, Any]] = []   # ramp curves from 0x098
    self.section: dict[str, Any] | None = None    # EV4 section camera from 0x094
    self.stub_exit_dist_m: float | None = None
    self.stub_exit_side: int = 0                  # 1=left, 2=right
    self.stub_target_dist_m: float | None = None
    self.last_093_debug: dict[str, Any] | None = None
    # EV4 native 2500m fork lane inference (0x099 segments + 0x09A paired 0xA9/0x49 legs + 0x094 tapers)
    self.fork_segments: list[tuple[float, int, int, int]] = []  # (mono, offset, lanes, fow)
    self.fork_legs: list[dict[str, Any]] = []
    self.fork_pairs: list[dict[str, Any]] = []
    self.fork_tapers: list[dict[str, Any]] = []
    self._fork_lane_state: tuple[int, int, int] | None = None
    self._fork_lane_since: float = 0.0
    self._fork_confirmed_key: tuple[float, int, int] | None = None
    self._fork_prep_key: tuple[float, int, int] | None = None

    self.rx_counts: dict[str, int] = {
      "0x093": 0, "0x094": 0, "0x098": 0, "0x099": 0, "0x09a": 0, "0x363": 0, "0x364": 0,
    }

  def update_odometry(self, v_ego_ms: float, dt: float) -> None:
    if dt > 0.0 and dt <= 1.0 and v_ego_ms > 0.0:
      self.total_dist_m += float(v_ego_ms) * float(dt)
    self._prune()

  def _prune(self) -> None:
    d = self.total_dist_m
    self.events = [ev for ev in self.events if ev["target"] >= d - 12.0]
    if self.cam_status_event is not None and not any(ev is self.cam_status_event for ev in self.events):
      self.cam_status_event = None
    self.curves = [c for c in self.curves if c["target"] >= d - 5.0]
    self.ramp_curves = [c for c in self.ramp_curves if c["target"] >= d - 5.0]
    if self.section is not None and self.section["end"] < d - 15.0:
      self.section = None
    if self.stub_target_dist_m is not None and self.stub_target_dist_m < d - 20.0:
      self.stub_target_dist_m = None
      self.stub_exit_side = 0
    self.fork_pairs = [fp for fp in self.fork_pairs if fp["other"]["target"] >= d - 40.0][-16:]
    self.fork_tapers = [tp for tp in self.fork_tapers if tp["end"] >= d - 40.0][-16:]
    if self.future_road_classes:
      remaining_rc: list[tuple[float, int]] = []
      for tgt_d, rc in self.future_road_classes:
        if tgt_d <= d + ADASIS_ROAD_CLASS_PROMOTE_MARGIN_M:
          self.road_class = rc
        else:
          remaining_rc.append((tgt_d, rc))
      self.future_road_classes = remaining_rc[-16:]

  def _add_event(
    self,
    ev_type: str,
    speed_kph: int,
    kind: int,
    offset_m: float,
    *,
    is_rear: bool = False,
    saturated: bool = False,
    path_index: int = 8,
  ) -> None:
    target = self.total_dist_m + offset_m
    for ev in self.events:
      if (
        ev["type"] == ev_type and
        ev["speed"] == speed_kph and
        ev["kind"] == kind and
        bool(ev.get("rear", False)) == bool(is_rear) and
        abs(ev["target"] - target) < 25.0
      ):
        if not saturated or ev.get("saturated", False):
          ev["target"] = target
        ev["saturated"] = bool(ev.get("saturated", False) and saturated)
        ev["path_index"] = path_index
        if ev_type == "bump":
          prev_min = float(ev.get("min_offset", offset_m))
          if offset_m < prev_min - ADASIS_BUMP_RECONFIRM_DELTA_M:
            ev["reconfirmed"] = True
          ev["min_offset"] = min(prev_min, offset_m)
        return
    new_ev: dict[str, Any] = {
      "type": ev_type,
      "speed": speed_kph,
      "kind": kind,
      "rear": bool(is_rear),
      "saturated": bool(saturated),
      "path_index": path_index,
      "target": target,
    }
    if ev_type == "bump":
      new_ev["min_offset"] = offset_m
      new_ev["reconfirmed"] = False
    self.events.append(new_ev)
    self.events.sort(key=lambda item: item["target"])
    del self.events[24:]

  def _add_curve(self, dest: list[dict[str, Any]], offset_m: float, span_m: float, raw_curv: int, *, is_ramp: bool) -> None:
    if raw_curv == 511 or not (0 <= raw_curv < 1023):
      return
    radius = abs(raw_curv - 511) * ADASIS_CURVE_RADIUS_SCALE
    if radius <= 1.0:
      return
    ref_speed_kph = min(250.0, max(15.0, math.sqrt(ADASIS_CURVE_TARGET_LAT_ACCEL * radius) * 3.6))
    if not is_ramp and 0.0 < span_m < 10.0 and ref_speed_kph <= 60.0:
      return
    target = self.total_dist_m + offset_m
    for item in dest:
      if abs(item["target"] - target) <= 3.0:
        item["target"] = target
        item["speed"] = ref_speed_kph
        item["span"] = span_m
        return
    dest.append({"target": target, "speed": ref_speed_kph, "span": span_m})
    dest.sort(key=lambda item: item["target"])
    del dest[48:]

  def _on_controlled_access(self) -> bool:
    return self.link_class in (1, 2, 3) or self.road_class in (1, 2)

  def _sync_hda_camera_status(self, now: float) -> bool:
    """Reconcile authoritative 0x364 MapSource==2 camera warning with 0x093 preview queue."""
    fresh_364 = self.last_364_mono > 0.0 and (now - self.last_364_mono) <= 3.0
    hda_cam_active = (
      fresh_364 and
      self.map_source == 2 and
      self.speed_limit_kph > 0 and
      not (self._on_controlled_access() and self.speed_limit_kph <= 30)
    )
    d = self.total_dist_m
    if hda_cam_active:
      cam_spd = int(self.speed_limit_kph)
      if cam_spd != self.cam_status_speed:
        if self.cam_status_event is not None:
          self.events = [ev for ev in self.events if ev is not self.cam_status_event]
          self.cam_status_event = None
        self.cam_status_speed = cam_spd
        lead_m = max(120.0, min(900.0, float(cam_spd) * ADASIS_WARNING_LEAD_M_PER_KPH))
        self.cam_status_target = d + lead_m

      if self.cam_status_event is not None and not any(ev is self.cam_status_event for ev in self.events):
        self.cam_status_event = None

      if self.cam_status_event is None:
        upper_bound = (self.cam_status_target if self.cam_status_target is not None else d) + ADASIS_CAMERA_MATCH_MARGIN_M
        matching = [
          ev for ev in self.events
          if ev["type"] == "camera"
          and int(ev["speed"]) == cam_spd
          and (d - 12.0) <= ev["target"] <= upper_bound
        ]
        if matching:
          hard = [ev for ev in matching if ev.get("rear", False) or ev["kind"] in (0, 1)]
          self.cam_status_event = hard[0] if hard else matching[0]
      return True

    # Warning ended on 0x364: immediately retire the matched camera event so decel stops cleanly
    if self.cam_status_event is not None:
      self.events = [ev for ev in self.events if ev is not self.cam_status_event]
      self.cam_status_event = None
    self.cam_status_speed = 0
    self.cam_status_target = None
    return False

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    if src != 0:
      return False
    t = time.monotonic() if now is None else float(now)
    n = len(dat)

    if addr == 0x363 and n == 16:
      # CANFD_NAVI_POSITION_363 (Bus 0, 16B; exclude Bus 1 32B message):
      # POS_OFFSET: 64|13@1+, POS_PATH_INDEX: 77|5@1+, POS_CYCLIC_COUNTER: 83|2@1+,
      # POS_RANGE_AVG_SPEED: 85|9@1+, MAP_FRC: 107|3@1+, MAP_FOW: 110|4@1+,
      # MAP_LANE_COUNT: 114|4@1+, MAP_SPEED_CODE: 118|5@1+
      val = int.from_bytes(dat[8:16], "little")
      self.pos_offset_m = val & 0x1FFF
      pos_path = (val >> 13) & 0x1F
      self.pos_path_index = pos_path
      self.pos_cyclic = (val >> 19) & 0x3
      raw_avg = (val >> 21) & 0x1FF
      self.pos_range_avg_raw = raw_avg
      self.pos_range_avg_speed_kph = raw_avg if (1 <= raw_avg <= ADASIS_RANGE_AVG_MAX_SPEED) else 0
      raw_lanes = (val >> 50) & 0xF
      self.map_lane_count = raw_lanes if (1 <= raw_lanes <= 14) else 0
      if pos_path == 8 and self.pos_offset_m < 8191 and raw_avg != 510:
        self.pos_map_frc = (val >> 43) & 0x7
        self.pos_map_fow = (val >> 46) & 0xF
        spc = (val >> 54) & 0x1F
        self.pos_map_speed_limit_kph = (spc - 1) * 5 if spc in (7, 9, 11, 13, 15, 17, 19, 21, 23) else 0
      else:
        self.pos_map_frc = 0
        self.pos_map_fow = 0
        self.pos_map_speed_limit_kph = 0
      self.last_363_mono = t
      self.last_rx_mono = t
      self.rx_counts["0x363"] += 1
      return True

    if addr == 0x364 and n == 16:
      val = int.from_bytes(dat[8:16], "little")
      self.link_class = val & 0x7
      self.frw_info = (val >> 3) & 0x7
      spd = dat[9]
      self.speed_limit_kph = spd if (10 <= spd <= 160) else 0
      self.country_code = (val >> 16) & 0x3FF
      self.map_source = (val >> 27) & 0x7
      self.toll_exist = (val >> 30) & 0x3
      self.tunnel_exist = (val >> 38) & 0x3
      self.last_364_mono = t
      self.last_rx_mono = t
      self.rx_counts["0x364"] += 1
      self._sync_hda_camera_status(t)
      return True

    if addr == 0x099 and n >= 16:
      chunk = dat[8:16]
      if _is_ff_padding(chunk) and n >= 24 and not _is_ff_padding(dat[16:24]):
        chunk = dat[16:24]
      if _is_ff_padding(chunk):
        # All-FF padding neither cancels nor renews the selected route (carrot b428e03fb).
        return False
      raw = int.from_bytes(chunk, "little")
      pidx = (raw >> 13) & 0x3F
      rstate = (raw >> 22) & 0x3
      rclass = (raw >> 24) & 0x7
      seg_fow = (raw >> 32) & 0xF
      seg_lanes = (raw >> 36) & 0xF
      seg_offset = raw & 0x1FFF
      if seg_offset == 0x1FFF:
        rstate = 3
      if pidx in (0, 63) and rstate in (0, 1):
        rstate = 3
      if rstate in (2, 3):
        if rclass != 7 and (seg_offset <= ADASIS_ROAD_CLASS_IMMEDIATE_OFFSET_M or self.road_class == 0):
          self.road_class = rclass
        self.future_road_classes.clear()
        self.curves.clear()
        self.ramp_curves.clear()
        self.events.clear()
        self.section = None
        self.cam_status_event = None
        self.path_index = None
        self.fork_segments.clear()
        self.fork_legs.clear()
        self.fork_pairs.clear()
        self.fork_tapers.clear()
      else:
        if rstate in (0, 1) and pidx not in (0, 63):
          if seg_fow != 0xF:
            self.segment_fow = seg_fow
          if 1 <= seg_lanes <= 14:
            self.segment_lane_count = seg_lanes
        path_changed = self.path_index is not None and self.path_index != pidx
        left_route = self.route_state == 1 and rstate != 1
        if path_changed or left_route:
          self.future_road_classes.clear()
        if rclass != 7:
          # Only overwrite current road_class immediately when segment is near (<=120 m) or road_class is unknown.
          # Distant future segments (e.g. offset=1669 m arterial ahead) are queued until approached so they
          # never prematurely block speed bumps on the current residential surface road.
          if seg_offset <= ADASIS_ROAD_CLASS_IMMEDIATE_OFFSET_M or self.road_class == 0:
            self.road_class = rclass
          elif seg_offset <= ADASIS_MAX_EVENT_DIST_M:
            tgt_rc = self.total_dist_m + float(seg_offset)
            self.future_road_classes = [
              item for item in self.future_road_classes if abs(item[0] - tgt_rc) >= 25.0
            ]
            self.future_road_classes.append((tgt_rc, rclass))
            self.future_road_classes.sort(key=lambda item: item[0])
            del self.future_road_classes[16:]
        if rstate == 1 and pidx == 8 and 0 < seg_offset <= ADASIS_MAX_EVENT_DIST_M:
          # Real EV4 transmits each 0x099 segment in a 3x redundancy burst (~40ms apart); deduplicate in place.
          seg_entry = (t, seg_offset, seg_lanes, seg_fow)
          seg_updated = False
          for idx in range(len(self.fork_segments) - 1, -1, -1):
            ts, off, sl, sf = self.fork_segments[idx]
            if abs(t - ts) <= 0.35 and off == seg_offset and sl == seg_lanes and sf == seg_fow:
              self.fork_segments[idx] = seg_entry
              seg_updated = True
              break
          if not seg_updated:
            self.fork_segments.append(seg_entry)
            del self.fork_segments[:-8]
        if self.route_state != rstate or self.path_index != pidx:
          self.curves.clear()
          self.ramp_curves.clear()
        if path_changed or left_route:
          kept = [self.cam_status_event] if (self.cam_status_event is not None and self.cam_status_speed > 0) else []
          self.events = kept
          if path_changed:
            self.section = None
        self.path_index = pidx
      self.route_state = rstate
      self.last_099_mono = t
      self.last_rx_mono = t
      self.rx_counts["0x099"] += 1
      return True

    if addr == 0x093 and n >= 16:
      chunk = dat[8:16]
      if _is_ff_padding(chunk):
        return False
      val = int.from_bytes(chunk, "little")
      pval = val & 0xFFFFFFFF
      offset = (val >> 32) & 0x1FFF
      pidx = (val >> 48) & 0x3F
      ptype = (val >> 54) & 0x1F
      self.rx_counts["0x093"] += 1
      self.last_rx_mono = t
      if ptype != 16 or pval in (0, 0xFFFFFFFF) or not (0 < offset <= ADASIS_MAX_EVENT_DIST_M):
        return True
      self.last_093_debug = {"pval": f"0x{pval:X}", "offset": int(offset), "pidx": int(pidx), "ptype": int(ptype)}

      # Reject invalid or side-branch path indices (only accept active path or MPP=8)
      if pidx in (0, 63):
        return True
      expected_pidx = self.path_index if self.path_index is not None else 8
      if pidx != expected_pidx:
        return True

      fresh_364 = self.last_364_mono > 0.0 and (t - self.last_364_mono) <= 3.0
      if pval == 6:
        if (
          not self._on_controlled_access() and
          self.road_class not in (1, 2, 3, 4) and
          not (fresh_364 and self.speed_limit_kph >= ADASIS_BUMP_MAX_ROAD_LIMIT_KPH)
        ):
          self._add_event("bump", 30, 6, float(offset), path_index=pidx)
      elif pval == 9:
        if not self._on_controlled_access():
          self._add_event("school_zone", 30, 9, float(offset), path_index=pidx)
      else:
        upper = pval >> 9
        low = pval & 0x1FF
        kind = low & 0xF
        spd_code = low >> 4
        if upper in (0, ADASIS_REAR_CAMERA_FLAG) and kind in ADASIS_CAMERA_KINDS and 1 < spd_code <= 31:
          spd_kph = (spd_code - 1) * 5
          is_rear = upper == ADASIS_REAR_CAMERA_FLAG
          if not (self._on_controlled_access() and spd_kph <= 30):
            self._add_event(
              "camera",
              spd_kph,
              kind,
              float(offset),
              is_rear=is_rear,
              saturated=(offset >= ADASIS_SATURATED_OFFSET_M),
              path_index=pidx,
            )
            self._sync_hda_camera_status(t)
      return True

    if addr == 0x094 and n >= 16:
      chunk = dat[8:16]
      if _is_ff_padding(chunk):
        return False
      val = int.from_bytes(chunk, "little")
      offset = val & 0x1FFF
      pidx = (val >> 13) & 0x3F
      dist_raw = (val >> 23) & 0x3FF
      v0 = (val >> 33) & 0x3FF
      v1 = (val >> 43) & 0x3FF
      ptype = (val >> 53) & 0x1F
      self.rx_counts["0x094"] += 1
      self.last_rx_mono = t
      if ptype == 1 and 0 <= offset <= ADASIS_MAX_EVENT_DIST_M and pidx not in (0, 63):
        if self.path_index is None or pidx == self.path_index:
          span = dist_raw * 2.0 if dist_raw < 1023 else 0.0
          self._add_curve(self.curves, float(offset), span, v0, is_ramp=False)
      elif ptype == 16 and v0 == 0 and (v1 & 0x1F) == 0 and pidx not in (0, 63):
        expected_pidx = self.path_index if self.path_index is not None else 8
        if pidx == expected_pidx:
          spd_code = v1 >> 5
          length = dist_raw * ADASIS_SECTION_DIST_SCALE
          if 7 < spd_code <= 31 and 0 < offset <= ADASIS_MAX_EVENT_DIST_M and length > 0.0:
            start = self.total_dist_m + float(offset)
            self.section = {"start": start, "end": start + length, "speed": (spd_code - 1) * 5}
      elif ptype == 16 and pidx == 8 and v0 == 1 and 0 < offset <= ADASIS_MAX_EVENT_DIST_M and 0 < dist_raw < 1023:
        # EV4 empirical taper profile (type 16, v0=1, even v1 in 2..12 -> lane = v1 // 2)
        # Real EV4 sends 0x094 taper frames in a 3x redundancy burst (~40ms apart); deduplicate in place.
        if 2 <= v1 <= 12 and (v1 % 2) == 0:
          start = self.total_dist_m + float(offset)
          taper_lane = v1 // 2
          taper_end = start + 2.0 * float(dist_raw)
          taper_updated = False
          for idx in range(len(self.fork_tapers) - 1, -1, -1):
            tp = self.fork_tapers[idx]
            if abs(t - tp["mono"]) <= 0.35 and abs(tp["start"] - start) <= 15.0 and tp["lane"] == taper_lane:
              tp["mono"] = t
              tp["start"] = start
              tp["end"] = taper_end
              tp["mainline"] = int(self.map_lane_count)
              taper_updated = True
              break
          if not taper_updated:
            self.fork_tapers.append({
              "mono": t,
              "start": start,
              "end": taper_end,
              "lane": taper_lane,
              "mainline": int(self.map_lane_count),
            })
            del self.fork_tapers[:-16]
      return True

    if addr == 0x098 and n >= 16:
      chunk = dat[8:16]
      if _is_ff_padding(chunk):
        return False
      val = int.from_bytes(chunk, "little")
      offset = val & 0x1FFF
      pidx = (val >> 13) & 0x3F
      dist_raw = (val >> 23) & 0x3FF
      v0 = (val >> 33) & 0x3FF
      ptype = (val >> 53) & 0x1F
      self.rx_counts["0x098"] += 1
      self.last_rx_mono = t
      if ptype == 1 and pidx == 9 and 0 <= offset <= ADASIS_MAX_EVENT_DIST_M:
        span = dist_raw * 2.0 if dist_raw < 1023 else 0.0
        self._add_curve(self.ramp_curves, float(offset), span, v0, is_ramp=True)
      return True

    if addr == 0x09A and n >= 16:
      chunk = dat[8:16]
      if _is_ff_padding(chunk) or chunk == b"\x00" * 8:
        return False
      val = int.from_bytes(chunk, "little")
      offset = val & 0x1FFF
      pidx = (val >> 13) & 0x3F
      sub_flags = (val >> 21) & 0x7
      branch_type = (val >> 24) & 0xFF
      route_flag = bool((val >> 35) & 0x1)
      turn_raw = (val >> 40) & 0xFF
      turn_angle = float(turn_raw - 256 if turn_raw >= 128 else turn_raw) * 1.40625
      fow = (val >> 48) & 0xF
      lanes = (val >> 52) & 0xF
      self.rx_counts["0x09a"] += 1
      self.last_rx_mono = t
      if 0 < offset <= ADASIS_MAX_EVENT_DIST_M:
        target_d = self.total_dist_m + float(offset)
        self.stub_target_dist_m = target_d
        if pidx == 8:
          leg = {
            "mono": t,
            "offset": offset,
            "target": target_d,
            "angle": turn_angle,
            "lanes": lanes,
            "fow": fow,
            "routed": route_flag,
          }
          if branch_type == 0xA9 and sub_flags == 0:
            # Real EV4 transmits each 0x09A frame in a 3x redundancy burst (~40ms apart); deduplicate in place
            # so len(primaries) == 1 succeeds when the paired 0x49 diverge branch arrives ~0.5s later.
            leg_updated = False
            for idx in range(len(self.fork_legs) - 1, -1, -1):
              prev_leg = self.fork_legs[idx]
              if (
                abs(t - prev_leg["mono"]) <= 0.35
                and abs(prev_leg["offset"] - offset) <= 10
                and abs(prev_leg["target"] - target_d) <= 15.0
                and abs(prev_leg["angle"] - turn_angle) <= 2.0
                and prev_leg["lanes"] == lanes
                and prev_leg["fow"] == fow
                and prev_leg["routed"] == route_flag
              ):
                self.fork_legs[idx] = leg
                leg_updated = True
                break
            if not leg_updated:
              self.fork_legs.append(leg)
              del self.fork_legs[:-8]
          elif branch_type == 0x49:
            primaries = [
              p for p in self.fork_legs
              if 0.0 <= (t - p["mono"]) <= 0.85
              and abs(p["offset"] - offset) < 30
              and abs(p["target"] - target_d) < 30.0
            ]
            if len(primaries) == 1:
              p = primaries[0]
              seg_matches = {
                (sl, sf) for ts, off, sl, sf in self.fork_segments
                if abs(ts - p["mono"]) <= 0.25 and off == p["offset"]
              }
              selected = bool(p["routed"] and leg["routed"] and seg_matches == {(p["lanes"], p["fow"])})
              pair_updated = False
              for idx in range(len(self.fork_pairs) - 1, -1, -1):
                fp = self.fork_pairs[idx]
                if (
                  abs(t - fp["other"]["mono"]) <= 0.35
                  and abs(fp["other"]["target"] - target_d) <= 20.0
                  and fp["primary"]["offset"] == p["offset"]
                ):
                  # Preserve first-seen other['mono'] so resolve_fork_lane key stability does not churn across 3x bursts.
                  keep_mono = fp["other"]["mono"]
                  merged_other = dict(leg)
                  merged_other["mono"] = keep_mono
                  self.fork_pairs[idx] = {"primary": p, "other": merged_other, "selected": selected}
                  pair_updated = True
                  break
              if not pair_updated:
                self.fork_pairs.append({"primary": p, "other": leg, "selected": selected})
                del self.fork_pairs[:-16]
              if p["angle"] > leg["angle"]:
                self.stub_exit_side = 2  # right fork
              elif p["angle"] < leg["angle"]:
                self.stub_exit_side = 1  # left fork
      return True

    return False

  def compute_curve_preview(
    self,
    *,
    left_blinker: bool = False,
    right_blinker: bool = False,
    fork_exit_armed: bool = False,
    curve_factor: float = 1.0,
    min_speed_kph: float = 35.0,
    now: float | None = None,
  ) -> tuple[float, float, bool]:
    """Return (preview_speed_kph, dist_m, is_ramp) or (0.0, 0.0, False) if no ADASIS curve active."""
    t = time.monotonic() if now is None else float(now)
    if self.last_364_mono <= 0.0 or (t - self.last_364_mono) > 3.0:
      return 0.0, 0.0, False
    if self.link_class not in ADASIS_ALLOWED_LINK_CLASSES or self.route_state not in (0, 1):
      return 0.0, 0.0, False

    cands_raw: list[tuple[dict[str, Any], bool]] = [(c, False) for c in self.curves]
    ramp_armed = (self.frw_info in ADASIS_RAMP_FRWINFO_VALUES) and ((left_blinker != right_blinker) or bool(fork_exit_armed))
    if ramp_armed:
      cands_raw.extend((c, True) for c in self.ramp_curves)

    best_prev = 250.0
    best_dist = 0.0
    best_ramp = False
    factor = max(0.5, min(1.5, float(curve_factor)))
    floor_kph = max(20.0, float(min_speed_kph))

    for c, is_ramp in cands_raw:
      if c["speed"] >= 200.0:
        continue
      dist = max(0.0, c["target"] - self.total_dist_m)
      if dist > 600.0:
        continue
      tgt_kph = max(floor_kph, c["speed"] / factor if factor > 1.0 else c["speed"] * (2.0 - factor))
      tgt_ms = tgt_kph / 3.6
      decel_d = max(0.0, dist - tgt_ms * ADASIS_CURVE_CONTROL_END_S)
      prev_kph = math.sqrt(tgt_ms * tgt_ms + 2.0 * ADASIS_CURVE_DECEL_RATE * decel_d) * 3.6
      if prev_kph < best_prev:
        best_prev = prev_kph
        best_dist = dist
        best_ramp = is_ramp

    if best_prev >= 180.0:
      return 0.0, 0.0, False
    return round(best_prev, 1), round(best_dist, 1), best_ramp

  def get_selected_highway_fork(self, now: float) -> tuple[int, float] | None:
    """Return (turn_info: 3=fork_left|4=fork_right, dist_m) for an upcoming selected-route highway fork pair."""
    fresh_364 = self.last_364_mono > 0.0 and (now - self.last_364_mono) <= 3.0
    if not (
      fresh_364
      and self.route_state == 1
      and self.link_class in ADASIS_CONTROLLED_ACCESS_LINK_CLASSES
      and self.fork_pairs
    ):
      return None
    d = self.total_dist_m
    best: tuple[float, int] | None = None
    for fp in self.fork_pairs:
      if not fp.get("selected", False):
        continue
      p, other = fp["primary"], fp["other"]
      if (now - other["mono"]) > 150.0:
        continue
      rem = other["target"] - d
      if not (0.0 < rem <= ADASIS_MAX_EVENT_DIST_M):
        continue
      delta = p["angle"] - other["angle"]
      if not (abs(p["angle"]) <= 60.0 and abs(other["angle"]) <= 60.0 and 5.0 <= abs(delta) <= 80.0):
        continue
      ti = 3 if delta < 0.0 else 4
      if best is None or rem < best[0]:
        best = (rem, ti)
    if best is None:
      return None
    return best[1], float(best[0])

  def resolve_fork_lane(
    self,
    *,
    turn_info: int,
    remaining_m: float,
    cur_lane: int,
    lane_cnt: int,
    now: float,
  ) -> dict[str, Any]:
    """Infer EV4 mainline fork prep lane (<=2500 m) and close-range exit-opening hold (<=700 m)."""
    out = {"fork_lane": 0, "fork_prep_lane": 0, "fork_lane_hold": False}
    prev_fork, self._fork_confirmed_key = self._fork_confirmed_key, None
    prev_prep, self._fork_prep_key = self._fork_prep_key, None
    base = int(self.map_lane_count)
    if self._fork_lane_state != (cur_lane, lane_cnt, base):
      self._fork_lane_state = (cur_lane, lane_cnt, base)
      self._fork_lane_since = now
    if not (
      self.fork_pairs
      and self.route_state == 1
      and self.link_class == 1
      and 1 <= cur_lane <= lane_cnt <= 6
      and 2 <= base <= 5
      and lane_cnt in (base, base + 1)
      and turn_info in (3, 4)
      and 30.0 <= remaining_m <= ADASIS_MAX_EVENT_DIST_M
    ):
      return out

    d = self.total_dist_m
    ahead = [fp for fp in self.fork_pairs if (now - fp["other"]["mono"]) <= 150.0 and fp["other"]["target"] > d - 40.0]
    matches = [fp for fp in ahead if abs(fp["other"]["target"] - d - remaining_m) <= 150.0]
    if len(matches) != 1 or not matches[0]["selected"]:
      return out
    p, other = matches[0]["primary"], matches[0]["other"]
    key = (other["mono"], turn_info, base)
    stable = (now - self._fork_lane_since) >= 0.25
    near = remaining_m <= 700.0 and (stable or prev_fork == key)
    earlier = any(fp["other"]["target"] < other["target"] - 50.0 for fp in ahead)
    prep = (
      lane_cnt == base
      and not earlier
      and (stable or prev_prep == key)
      and abs(other["target"] - d - remaining_m) <= 100.0
    )
    if not (near or prep):
      return out
    delta = p["angle"] - other["angle"]
    if not (1 <= p["lanes"] <= 5 and 1 <= other["lanes"] <= 5 and abs(p["angle"]) <= 60.0 and abs(other["angle"]) <= 60.0 and 5.0 <= abs(delta) <= 80.0):
      return out

    if turn_info == 3:
      # Left mainline split: stay in nearest of the leftmost continuing lanes
      if delta < 0.0 and p["angle"] <= 0.0 and p["lanes"] < base and (p["lanes"] + other["lanes"]) in (base, base + 1):
        if prep:
          out["fork_prep_lane"] = min(cur_lane, p["lanes"])
          self._fork_prep_key = key
        if near:
          out["fork_lane"] = min(cur_lane, p["lanes"])
          out["fork_lane_hold"] = cur_lane <= p["lanes"]
          self._fork_confirmed_key = key
      return out

    if delta <= 0.0 or p["angle"] <= 0.0:
      return out
    tapers = [tp for tp in self.fork_tapers if (now - tp["mono"]) <= 150.0 and abs(tp["end"] - other["target"]) <= 50.0]
    if len(tapers) != 1:
      return out
    taper = tapers[0]
    if taper["lane"] != base + 1 and not (taper["lane"] == base == taper["mainline"] + 1):
      return out
    if prep and taper["lane"] == base + 1 and taper["mainline"] == base and abs(taper["end"] - other["target"]) <= 15.0:
      out["fork_prep_lane"] = base
      self._fork_prep_key = key
    if not near:
      return out
    out["fork_lane"] = base + 1
    opening = stable and lane_cnt == base + 1 and not earlier and d >= taper["start"]
    out["fork_lane_hold"] = cur_lane > base or (cur_lane == base and not opening)
    self._fork_confirmed_key = key
    return out

  def to_dict(
    self,
    now: float,
    *,
    left_blinker: bool = False,
    right_blinker: bool = False,
    fork_exit_armed: bool = False,
  ) -> dict[str, Any]:
    fresh_364 = self.last_364_mono > 0.0 and (now - self.last_364_mono) <= 3.0
    if self.route_state == 1 and self.last_099_mono > 0.0:
      if (now - self.last_099_mono) > ADASIS_ROUTE_TIMEOUT_S or (self.last_364_mono > 0.0 and (now - self.last_364_mono) > 5.0):
        self.route_state = 0
    self._prune()
    hda_cam_active = self._sync_hda_camera_status(now)
    d = self.total_dist_m

    cam_speed, cam_dist, cam_kind = 0, 0.0, 0
    cam_is_rear = False
    cam_confirmed = False
    bump_dist = 0.0

    if hda_cam_active and self.cam_status_speed > 0:
      # Authoritative 0x364 MapSource == 2 active speed camera warning:
      # always honor the vehicle's actual speed limit (e.g., 60 km/h), never let a mismatched
      # 30 km/h preview or bump hijack it.
      cam_speed = int(self.cam_status_speed)
      cam_confirmed = True
      if self.cam_status_event is not None:
        cam_dist = round(max(1.0, self.cam_status_event["target"] - d), 1)
        cam_kind = int(self.cam_status_event["kind"])
        cam_is_rear = bool(self.cam_status_event.get("rear", False))
      else:
        rem = (self.cam_status_target - d) if self.cam_status_target is not None else 0.0
        cam_dist = round(max(1.0, rem), 1)
        cam_kind = 0
        cam_is_rear = False
    else:
      for ev in self.events:
        if ev["type"] != "camera":
          continue
        rem = ev["target"] - d
        if rem <= 0.0:
          continue
        ev_spd = int(ev["speed"])
        ev_kind = int(ev["kind"])
        ev_rear = bool(ev.get("rear", False))
        # Ignore unconfirmed mobile enforcement zones (kind 3) until 0x364 MapSource == 2 warns.
        if ev_kind == 3 and not ev_rear:
          continue
        # On expressway mainline (link_class==1, MapSource==1, 80..150 kph, no active section),
        # suppress distant (>600m) unconfirmed box speedcam previews (kind==2, >=80 kph)
        # until 0x364 MapSource==2 confirms or we are within 600m (never hides fixed kind 0/1).
        if (
          fresh_364
          and self.link_class == 1
          and self.map_source == 1
          and 80 <= self.speed_limit_kph <= 150
          and self.section is None
          and ev_kind == 2
          and not ev_rear
          and ev_spd >= 80
          and rem > 600.0
        ):
          continue
        # Guard against unconfirmed side-street/ghost 30 km/h cameras hijacking >= 50 km/h roads:
        # wait for 0x364 MapSource == 2 to confirm when the preview is far below the posted limit.
        if fresh_364 and self.speed_limit_kph >= 50 and (ev_spd <= 30 or ev_spd <= self.speed_limit_kph - 30):
          continue
        cam_speed = ev_spd
        cam_dist = round(rem, 1)
        cam_kind = ev_kind
        cam_is_rear = ev_rear
        break

    bump_road_allowed = (
      not self._on_controlled_access() and
      self.road_class not in (1, 2, 3, 4) and
      not (fresh_364 and self.speed_limit_kph >= ADASIS_BUMP_MAX_ROAD_LIMIT_KPH)
    )
    if bump_road_allowed:
      has_segment = self.last_099_mono > 0.0
      for ev in self.events:
        if ev["type"] != "bump":
          continue
        rem = ev["target"] - d
        if not (0.0 < rem <= 350.0):
          continue
        if has_segment and not (
          self.route_state == 1 or
          self.road_class == 6 or
          (ev.get("reconfirmed", False) and rem <= 250.0)
        ):
          continue
        bump_dist = round(rem, 1)
        break

    sec_speed, sec_dist = 0, 0.0
    if self.section is not None and (self.section["start"] - 20.0) <= d <= self.section["end"]:
      sec_speed = int(self.section["speed"])
      sec_dist = round(max(0.0, self.section["end"] - d), 1)

    crv_kph, crv_dist, crv_ramp = self.compute_curve_preview(
      left_blinker=left_blinker,
      right_blinker=right_blinker,
      fork_exit_armed=fork_exit_armed,
      now=now,
    )
    stub_dist = 0.0
    if self.stub_target_dist_m is not None:
      rem_stub = self.stub_target_dist_m - d
      if 0.0 < rem_stub <= 1200.0:
        stub_dist = round(rem_stub, 1)
    fresh_363 = self.last_363_mono > 0.0 and (now - self.last_363_mono) <= 1.5
    pos_live = bool(fresh_364 and fresh_363 and self.pos_offset_m != 8191 and self.pos_range_avg_raw < 510)
    highway_exit_active = bool(fresh_364 and self.link_class in ADASIS_ALLOWED_LINK_CLASSES and self.frw_info in ADASIS_RAMP_FRWINFO_VALUES)
    eff_speed_limit_kph = (
      self.speed_limit_kph
      if (fresh_364 and self.speed_limit_kph > 0)
      else (self.pos_map_speed_limit_kph if (fresh_363 and self.pos_map_speed_limit_kph > 0) else 0)
    )
    return {
      "available": fresh_364 or (self.last_rx_mono > 0.0 and (now - self.last_rx_mono) <= 5.0),
      "speed_limit_kph": eff_speed_limit_kph,
      "pos_map_speed_limit_kph": self.pos_map_speed_limit_kph if fresh_363 else 0,
      "pos_map_frc": self.pos_map_frc if fresh_363 else 0,
      "pos_map_fow": self.pos_map_fow if fresh_363 else 0,
      "link_class": self.link_class if fresh_364 else 0,
      "road_type_label": ADASIS_ROAD_TYPE_MAP.get(self.link_class, "") if fresh_364 else "",
      "frw_info": self.frw_info if fresh_364 else 0,
      "highway_exit_active": highway_exit_active,
      "stub_dist_m": stub_dist,
      "stub_exit_side": int(self.stub_exit_side) if stub_dist > 0.0 else 0,
      "toll_exist": self.toll_exist if fresh_364 else 0,
      "toll_active": bool(fresh_364 and self.toll_exist == 1),
      "tunnel_exist": self.tunnel_exist if fresh_364 else 0,
      "tunnel_active": bool(fresh_364 and self.tunnel_exist == 1),
      "country_code": self.country_code if fresh_364 else 0,
      "map_source": self.map_source if fresh_364 else 0,
      "route_state": self.route_state,
      "road_class": self.road_class,
      "path_index": self.path_index,
      "pos_live": pos_live,
      "pos_range_avg_speed_kph": self.pos_range_avg_speed_kph if fresh_363 else 0,
      "map_lane_count": self.map_lane_count if fresh_363 else 0,
      "segment_fow": self.segment_fow,
      "segment_lane_count": self.segment_lane_count,
      "cam_speed_kph": cam_speed,
      "cam_dist_m": cam_dist,
      "cam_kind": cam_kind,
      "cam_is_rear": cam_is_rear,
      "cam_confirmed": cam_confirmed,
      "bump_dist_m": bump_dist,
      "section_speed_kph": sec_speed,
      "section_dist_m": sec_dist,
      "curve_preview_kph": crv_kph,
      "curve_dist_m": crv_dist,
      "curve_is_ramp": crv_ramp,
      "last_093": dict(self.last_093_debug) if self.last_093_debug else None,
      "rx_counts": dict(self.rx_counts),
    }


class Ev4SectionAverage:
  """Flexible banked-time section-camera average-speed controller (ported from carrot section_average.py)."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.active: bool = False
    self.unlocked: bool = False
    self.section_key: Any = None
    self.limit_kph: float = 0.0
    self.start_time: float = 0.0
    self.start_distance: float = 0.0
    self.last_time: float = 0.0
    self.last_distance: float = 0.0
    self.allowed_distance: float = 0.0
    self.actual_distance: float = 0.0
    self.inactive_since: float | None = None

  def _limit_ms(self) -> float:
    return max(1.0, self.limit_kph / 3.6)

  def update(
    self,
    section_active: bool,
    limit_kph: float,
    now: float,
    total_distance: float,
    *,
    section_key: Any = None,
    auto_unlock: bool = True,
  ) -> None:
    if section_active and limit_kph > 0.0:
      self.inactive_since = None
      key = section_key if section_key is not None else int(round(limit_kph))
      if not self.active or key != self.section_key:
        self.reset()
        self.active = True
        self.section_key = key
        self.limit_kph = float(limit_kph)
        self.start_time = now
        self.start_distance = total_distance
        self.last_time = now
        self.last_distance = total_distance
        self.allowed_distance = 0.0
        self.actual_distance = 0.0
      else:
        dt = max(0.0, now - self.last_time)
        dd = max(0.0, total_distance - self.last_distance)
        self.limit_kph = float(limit_kph)
        self.allowed_distance += self._limit_ms() * dt
        self.actual_distance += dd
        self.last_time = now
        self.last_distance = total_distance
      if auto_unlock:
        self.unlocked = True
    elif self.active:
      if self.inactive_since is None:
        self.inactive_since = now
      elif (now - self.inactive_since) >= EV4_SECTION_END_DEBOUNCE_S:
        self.reset()

  def bank_seconds(self, now: float, total_distance: float) -> float:
    if not self.active:
      return 0.0
    v_ms = self._limit_ms()
    dt = max(0.0, now - self.last_time)
    dd = max(0.0, total_distance - self.last_distance)
    allowed = self.allowed_distance + v_ms * dt
    actual = self.actual_distance + dd
    return (allowed - actual) / v_ms

  def avg_speed_kph(self, now: float, total_distance: float) -> float:
    if not self.active:
      return 0.0
    elapsed = max(0.0, now - self.start_time)
    if elapsed < 1.0:
      return 0.0
    traveled = max(0.0, total_distance - self.start_distance)
    return round((traveled / elapsed) * 3.6, 1)

  def allowance_kph(self, now: float, total_distance: float, *, remaining_distance: float | None = None) -> float:
    if not self.active or not self.unlocked:
      return 0.0
    bank = self.bank_seconds(now, total_distance)
    if bank <= EV4_SECTION_MIN_BANK_S:
      return 0.0
    horizon_m = EV4_SECTION_SPEND_HORIZON_M
    if remaining_distance is not None and remaining_distance > 0.0:
      horizon_m = min(EV4_SECTION_SPEND_HORIZON_M, max(EV4_SECTION_MIN_HORIZON_M, float(remaining_distance)))
    remaining_time = horizon_m / self._limit_ms() - bank
    if remaining_time <= horizon_m / (EV4_SECTION_MAX_ALLOWANCE_KPH / 3.6):
      return EV4_SECTION_MAX_ALLOWANCE_KPH
    return round(min(EV4_SECTION_MAX_ALLOWANCE_KPH, (horizon_m / remaining_time) * 3.6), 1)


class Ev4NaviTurnDecoder:
  """Selected-route ADASIS city-turn hints from 0x099/0x09A/0x363 (ported from carrot navi_turn.py).

  Never uses unguided MPP (requires route==1 & STUB_ROAD_ATTR bit 3) and yields unconditionally to explicit 0x2A3 TBT.
  """

  def __init__(self) -> None:
    self.path: int | None = None
    self.route_time: float = 0.0
    self.reset_time: float = 0.0
    self.points: list[dict[str, Any]] = []
    self._rs2_hold_point: dict[str, Any] | None = None
    self._rs2_hold_until: float = 0.0
    self.last_time: float | None = None
    self.last_distance: float | None = None
    self.explicit_tbt_seen: bool = False

  def reset(self) -> None:
    self.path = None
    self.points = []
    self._rs2_hold_point = None
    self._rs2_hold_until = 0.0
    self.route_time = 0.0
    self.reset_time = 0.0

  def _sync_distance(self, distance: float, now: float) -> float | None:
    if not math.isfinite(distance):
      self.path, self.points = None, []
      return None
    if ((self.last_time is not None and now < self.last_time - 2.5) or
        (self.last_distance is not None and distance < self.last_distance - 0.5)):
      self.path, self.points = None, []
      self.reset_time = now
      self.last_time = now
      self.last_distance = distance
    else:
      self.last_time = max(self.last_time, now) if self.last_time is not None else now
      self.last_distance = max(distance, self.last_distance if self.last_distance is not None else distance)
    return self.last_distance

  def feed_segment_099(self, dat: bytes, now: float) -> None:
    if len(dat) < 16:
      return
    chunk = dat[8:16]
    if _is_ff_padding(chunk) and len(dat) >= 24 and not _is_ff_padding(dat[16:24]):
      chunk = dat[16:24]
    if _is_ff_padding(chunk):
      return
    raw = int.from_bytes(chunk, "little")
    route = (raw >> 22) & 0x3
    path = (raw >> 13) & 0x3F
    if (raw & 0x1FFF) == 0x1FFF:
      route = 3
    if route != 1 or path in (0, 63) or path != self.path:
      # Preserve an imminent turn (<=80m) briefly across EV4's transient rs=2 intersection re-anchor
      # so TBT does not vanish 30m before turning. Explicit route cancel (rs=0/3) clears immediately.
      if route == 2 and self.points and self.last_distance is not None:
        first = self.points[0]
        rem = float(first["target"] - self.last_distance)
        if first.get("side", 0) != 0 and -10.0 <= rem <= 80.0:
          self._rs2_hold_point = dict(first)
          self._rs2_hold_until = now + 3.0
      elif route != 2:
        self._rs2_hold_point = None
        self._rs2_hold_until = 0.0
      self.points = []
      self.reset_time = now
      if route != 1 or path in (0, 63):
        self.explicit_tbt_seen = False
    self.path = path if (route == 1 and path not in (0, 63)) else None
    self.route_time = now

  def feed_stub_09a(
    self,
    dat: bytes,
    now: float,
    distance: float,
    *,
    live: bool,
    tbt_present: bool,
  ) -> None:
    if len(dat) < 16 or _is_ff_padding(dat[8:16]):
      return
    dist = self._sync_distance(distance, now)
    if dist is None:
      return
    self.explicit_tbt_seen |= bool(tbt_present)
    if not live or self.explicit_tbt_seen or now <= self.reset_time or self.path is None:
      return
    val = int.from_bytes(dat[8:16], "little")
    offset = float(val & 0x1FFF)
    path_idx = (val >> 13) & 0x3F
    sub_path_flags = (val >> 21) & 0x7
    branch_type = (val >> 24) & 0xFF
    road_attr = (val >> 32) & 0xFF
    angle = float(struct.unpack("<b", dat[13:14])[0]) * 1.40625

    if branch_type != 0xA9 or sub_path_flags != 0 or path_idx != self.path:
      return
    if not (road_attr & 8):
      self.points, self.path = [], None
      self.reset_time = now
      return
    # Verified on real Kia EV4 Stock Navi (00000101 seg 40): routed angled turns/ramps appear at 35..45 deg (e.g. 40.8 deg).
    if not (0.0 < offset <= 2000.0 and 35.0 <= abs(angle) <= 135.0):
      return

    self._rs2_hold_point = None
    self._rs2_hold_until = 0.0
    target = dist + offset
    side = 1 if angle < 0.0 else 2
    near = next((p for p in self.points if abs(p["target"] - target) < 15.0), None)
    if near is not None:
      if near["side"] != side:
        near["side"] = 0
      return
    point: dict[str, Any] = {"target": target, "side": side, "angle": angle, "created": now, "passed": None}
    # Reject tight compound U-turns (<35m apart, e.g. median-split double 90deg),
    # without canceling distinct consecutive block turns 40..60m apart (EV4 00000101 seg 56: 41.5m).
    for other in self.points:
      if abs(other["target"] - target) < 35.0 and abs(other["angle"] + angle) > 135.0:
        other["side"] = point["side"] = 0
    self.points.append(point)
    self.points.sort(key=lambda p: p["target"])
    del self.points[32:]

  def evaluate(
    self,
    now: float,
    distance: float,
    *,
    live: bool,
    link_class: int,
    tbt_present: bool,
  ) -> tuple[int, float] | None:
    dist = self._sync_distance(distance, now)
    if dist is None:
      return None
    self.explicit_tbt_seen |= bool(tbt_present)
    if not live or self.explicit_tbt_seen:
      self.points = []
      self._rs2_hold_point = None
      self._rs2_hold_until = 0.0
    if self.path is None or not (-2.5 <= now - self.route_time <= 600.0):
      self.path, self.points = None, []
      if not (-2.5 <= now - self.route_time <= 600.0):
        self._rs2_hold_point = None
        self._rs2_hold_until = 0.0
    if not live or self.explicit_tbt_seen:
      return None

    eval_now = self.last_time if self.last_time is not None else now
    remaining: list[dict[str, Any]] = []
    for point in self.points:
      offset = point["target"] - dist
      if offset <= 0.0 and point["passed"] is None:
        point["passed"] = eval_now
      if offset > -35.0 and (point["passed"] is None or (eval_now - point["passed"]) < 8.0):
        remaining.append(point)
    self.points = remaining

    if link_class not in (0, 4, 5):
      return None
    if not self.points:
      hp = self._rs2_hold_point
      if hp is not None and eval_now <= self._rs2_hold_until:
        rem_h = float(hp["target"] - dist)
        if -15.0 <= rem_h <= 85.0 and int(hp.get("side", 0)) != 0:
          return int(hp["side"]), rem_h
      self._rs2_hold_point = None
      self._rs2_hold_until = 0.0
      return None
    if self.points[0]["side"] == 0:
      return None
    point = self.points[0]
    rem = float(point["target"] - dist)
    min_age_s = 0.3 if rem <= 80.0 else 1.0
    if (eval_now - point["created"]) < min_age_s:
      return None
    return int(point["side"]), rem


class Ev4VehicleGpsDecoder:
  """Receive-only Kia EV4 CAN-FD vehicle GPS decoder (0x206, Bus 0, 32 bytes; ported from carrot vehicle_gps.py)."""

  def __init__(self) -> None:
    self.lat: float = 0.0
    self.lon: float = 0.0
    self.heading_deg: float | None = None
    self.speed_ms: float = 0.0
    self.rx_count: int = 0
    self.last_rx_mono: float = 0.0
    self._last_point: tuple[float, float] | None = None
    self._frozen_travel_m: float = 0.0
    self._last_odo_mono: float = 0.0
    self.frozen: bool = False
    self.valid: bool = False

  @staticmethod
  def _displacement_m(a: tuple[float, float], b: tuple[float, float]) -> float:
    dy = math.radians(b[0] - a[0]) * 6_371_000.0
    dx = math.radians(b[1] - a[1]) * 6_371_000.0 * math.cos(math.radians((a[0] + b[0]) * 0.5))
    return math.hypot(dx, dy)

  def update_odometry(self, v_ego_ms: float, now: float) -> None:
    if self._last_odo_mono > 0.0:
      dt = now - self._last_odo_mono
      if 0.0 < dt <= CANFD_GPS_TIMEOUT_S and math.isfinite(v_ego_ms) and 0.0 <= v_ego_ms <= 90.0:
        self._frozen_travel_m += v_ego_ms * dt
        if self._frozen_travel_m > 35.0 and self.last_rx_mono > 0.0:
          self.frozen = True
    self._last_odo_mono = now

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    if src != 0 or addr != 0x206 or len(dat) != 32:
      return False
    t = time.monotonic() if now is None else float(now)
    raw_lat, raw_lon = struct.unpack("<ii", dat[16:24])
    if raw_lat in CANFD_GPS_INVALID_INT32 or raw_lon in CANFD_GPS_INVALID_INT32:
      self.valid = False
      return True
    lat = raw_lat * CANFD_GPS_COORD_SCALE
    lon = raw_lon * CANFD_GPS_COORD_SCALE
    if not (math.isfinite(lat) and math.isfinite(lon) and abs(lat) <= 85.05112878 and abs(lon) <= 180.0):
      self.valid = False
      return True
    if abs(lat) < 1e-4 and abs(lon) < 1e-4:
      self.valid = False
      return True
    raw_hdg, raw_spd = struct.unpack("<HH", dat[24:28])
    hdg = None if raw_hdg == 0xFFFF else round((raw_hdg * CANFD_GPS_HEADING_SCALE) % 360.0, 1)
    pt = (lat, lon)
    if self._last_point is None or self._displacement_m(self._last_point, pt) >= 0.5:
      self._last_point = pt
      self._frozen_travel_m = 0.0
      self.frozen = False
    self.lat = round(lat, 6)
    self.lon = round(lon, 6)
    self.heading_deg = hdg
    self.speed_ms = round(raw_spd * 0.01, 2) if raw_spd != 0xFFFF else 0.0
    self.rx_count += 1
    self.last_rx_mono = t
    self.valid = True
    return True

  def to_dict(self, now: float) -> dict[str, Any]:
    fresh = self.last_rx_mono > 0.0 and (now - self.last_rx_mono) <= CANFD_GPS_TIMEOUT_S
    ok = bool(fresh and self.valid and not self.frozen)
    return {
      "available": fresh,
      "valid": ok,
      "frozen": bool(fresh and self.frozen),
      "lat": self.lat if fresh and self.valid else 0.0,
      "lon": self.lon if fresh and self.valid else 0.0,
      "heading_deg": self.heading_deg if (fresh and self.valid) else None,
      "speed_ms": self.speed_ms if (fresh and self.valid) else 0.0,
      "rx_count": self.rx_count,
    }


class Ev4TbtDecoder:
  """Pure-Python decoder for Kia EV4 24B 0x2A3 Stock Navi & CarPlay TMap TBT with empirical distance calibration."""

  def __init__(self) -> None:
    self.rx_count: int = 0
    self.last_rx_mono: float = 0.0
    self.last_code: int = 0
    self.label: str = ""
    self.direction: str = "none"
    self.turn_info: int = 0
    self.mode: str = ""  # "stock" or "carplay"
    self.is_carplay: bool = False
    self.dist_m: float = 0.0
    self.next_dist_m: float = 0.0
    self.last_hex: str = ""
    # Distance anchor & CarPlay transition state
    self._anchor_key: tuple[int, int, int, bool] | None = None
    self._anchor_dist_m: float = 0.0
    self._anchor_odo_m: float = 0.0
    self._last_step_m: float = 10.0
    self._last_raw_dist_m: float = 0.0
    self._carplay_key: tuple[int, int] | None = None
    self._carplay_ts: float = 0.0
    self._carplay_confirm_after: float = 0.0
    self._pending: bool = False
    self.roundabout_exiting: bool = False
    self._total_dist_m: float = 0.0
    self._v_ego_ms: float = 0.0

  @staticmethod
  def _stock_tbt_bias(raw_dist: float, v_ego_ms: float) -> float:
    if raw_dist >= 1000.0:
      return TBT_STOCK_KM_BIAS_M
    if raw_dist >= 300.0:
      return max(TBT_STOCK_100M_MIN_BIAS_M, TBT_STOCK_100M_BIAS_M - TBT_STOCK_100M_LAG_S * max(0.0, v_ego_ms))
    if raw_dist >= 10.0:
      return TBT_STOCK_10M_BIAS_M
    return 0.0

  def _carplay_transition_pending(self, display_type: int, side_street: int, scale: int, raw_dist: int, now: float) -> bool:
    key = (display_type, raw_dist) if (
      side_street == 0xFFFF and scale == 0
      and display_type not in TBT_INACTIVE_TYPES and 0 <= raw_dist <= TBT_CARPLAY_TRANSITION_DIST_M
    ) else None
    prev = self._carplay_key
    if key != prev:
      reused = (key is not None and prev is not None and key[1] == prev[1]
                and 0.0 < (now - self._carplay_ts) <= TBT_TIMEOUT_S)
      self._carplay_confirm_after = (now + TBT_CARPLAY_TRANSITION_CONFIRM_S) if reused else 0.0
      self._carplay_key = key
    self._carplay_ts = now
    return key is not None and now < self._carplay_confirm_after

  def update_odometry(self, total_dist_m: float, v_ego_ms: float) -> None:
    self._total_dist_m = float(total_dist_m)
    self._v_ego_ms = max(0.0, float(v_ego_ms))
    if self._anchor_key is not None:
      traveled = max(0.0, self._total_dist_m - self._anchor_odo_m)
      floor_dist = max(0.0, self._last_raw_dist_m - self._last_step_m)
      if self.is_carplay and traveled > max(TBT_CARPLAY_STALE_MIN_M, 2.0 * self._last_step_m):
        floor_dist = 0.0
      self.dist_m = max(floor_dist, self._anchor_dist_m - traveled)

  @staticmethod
  def _decode_display_type(
    display_type: int,
    direction_raw: int,
    *,
    is_carplay: bool,
    link_class: int,
  ) -> tuple[str, str, int] | None:
    controlled = link_class in ADASIS_CONTROLLED_ACCESS_LINK_CLASSES
    if display_type == 0x46:
      return ("좌회전", "left", 1)
    if display_type == 0x47:
      return ("좌측 분기", "fork_left", 3) if controlled else ("좌측 방향", "left", 1)
    if not is_carplay and display_type in TBT_STOCK_ROUNDABOUT_TYPES:
      return ("회전교차로", "roundabout", 10)
    if is_carplay and display_type in TBT_CARPLAY_ROUNDABOUT_TYPES:
      lbl = TBT_CODE_MAP.get(display_type, ("회전교차로", "roundabout", 10))[0]
      return (lbl, "roundabout", 10)
    if display_type in (0x43, 0x63):
      return ("우회전(연속)" if display_type == 0x63 else "우회전", "right", 2)
    if display_type == 0x51 or (display_type == 0x2C and direction_raw == 0x0C):
      return ("고가 옆길 분기", "fork_right", 4) if controlled else ("우측 옆길", "right", 2)
    if display_type == 0x41:
      return ("직진", "straight", 9) if is_carplay else ("좌측 분기", "fork_left", 3)
    if display_type == 0x42:
      return ("우측 방향", "right", 2) if (is_carplay and not controlled) else ("우측 분기", "fork_right", 4)
    if display_type in (0x93, 0x95, 0xA1, 0xA4, 0x11):
      lbl = TBT_CODE_MAP.get(display_type, ("우측 분기", "fork_right", 4))[0]
      return (lbl, "fork_right", 4)
    if display_type == 0x0D:
      if direction_raw == 0x00:
        return ("좌측 분기", "fork_left", 3)
      if 0x20 <= direction_raw <= 0x2F:
        return ("좌측 분기", "fork_left", 3) if controlled else ("좌측 방향", "left", 1)
      if direction_raw == 0x03:
        return ("우측 분기", "fork_right", 4)
      return ("직진", "straight", 9)
    if display_type in (0xB2, 0x30):
      return ("톨게이트", "toll", 6)
    if display_type == 0x48:
      # On freeway/IC/JC links, 0x48 is a ~180 deg loop connector, never a stop-and-turn U-turn.
      return ("루프 램프", "straight", 9) if controlled else ("유턴", "uturn", 7)
    if display_type in (0x70, 0x72):
      return ("목적지 접근", "dest", 8)
    if display_type in (0x2C, 0x2E, 0x4C, 0x54, 0x58, 0x5B, 0x73, 0x77, 0xB7):
      lbl = TBT_CODE_MAP.get(display_type, ("직진", "straight", 9))[0]
      return (lbl, "straight", 9)
    return None

  def feed_frame(
    self,
    src: int,
    addr: int,
    dat: bytes,
    now: float | None = None,
    *,
    link_class: int = 0,
    total_dist_m: float | None = None,
    v_ego_ms: float | None = None,
  ) -> bool:
    if addr != 0x2A3 or src not in (0, 2) or len(dat) < 16:
      return False
    # Reject 32-byte CAM_0x2a3 or non-TBT payloads when full 24-byte layout checks apply
    if len(dat) == 24:
      if dat[3:8] != b"\x00\x00\x00\x00\x00" or dat[22:24] != b"\x00\x00":
        return False
    elif len(dat) > 24:
      return False

    t = time.monotonic() if now is None else float(now)
    if total_dist_m is not None:
      self._total_dist_m = float(total_dist_m)
    if v_ego_ms is not None:
      self._v_ego_ms = max(0.0, float(v_ego_ms))

    b8 = dat[8]
    side_street = int.from_bytes(dat[9:11], "little")
    b11 = dat[11]
    raw_dist_u16 = int.from_bytes(dat[12:14], "little")
    scale = dat[14] & 0x0F
    dist_dec = (dat[15] >> 4) & 0x0F

    is_carplay = (side_street == 0xFFFF) or (b8 in (0x93, 0x95))
    self.is_carplay = is_carplay
    self.mode = "carplay" if is_carplay else "stock"

    self.rx_count += 1
    self.last_rx_mono = t
    self.last_code = b8
    self.last_hex = dat[:min(24, len(dat))].hex()

    pending = self._carplay_transition_pending(b8, side_street, scale, raw_dist_u16, t)
    self._pending = pending

    if b8 in TBT_INACTIVE_TYPES:
      self._anchor_key = None
      self.dist_m = 0.0
      self.next_dist_m = 0.0
      self.roundabout_exiting = False
      lbl, direction, ti = TBT_CODE_MAP.get(b8, ("", "none", 0))
      self.label, self.direction, self.turn_info = lbl, direction, ti
      return True

    decoded = self._decode_display_type(b8, b11, is_carplay=is_carplay, link_class=link_class)
    if pending or decoded is None:
      self._anchor_key = None
      if decoded is None:
        self.label, self.direction, self.turn_info = (f"안내(0x{b8:02X})", "none", 0)
      return True

    lbl, direction, ti = decoded

    # Decode distance (meters) from 24-byte layout
    dist_valid = raw_dist_u16 != 0xFFFF and scale in (0, 1) and not (scale == 1 and dist_dec > 9)
    if dist_valid:
      if scale == 1:
        raw_dist_m = raw_dist_u16 * 1000.0 + dist_dec * 100.0
        step_m = 100.0
      else:
        raw_dist_m = float(raw_dist_u16)
        if is_carplay:
          step_m = 5.0
        else:
          step_m = 100.0 if raw_dist_u16 >= 300 else (10.0 if raw_dist_u16 >= 10 else 5.0)
    else:
      raw_dist_m = 0.0
      step_m = 10.0

    next_dist_m = 0.0
    if len(dat) >= 22:
      next_dec = dat[17] & 0x0F
      next_scale = (dat[17] >> 4) & 0x0F
      next_raw = int.from_bytes(dat[20:22], "little")
      if next_raw != 0xFFFF and next_scale in (0, 1) and not (next_scale == 1 and next_dec > 9):
        next_dist_m = (next_raw * 1000.0 + next_dec * 100.0) if next_scale == 1 else float(next_raw)

    prev = self._anchor_key
    if prev is not None and prev[3] != is_carplay:
      prev = None

    # EV4 stock roundabout continuity: 0x60/0x69 -> short 0x43 inside roundabout keeps roundabout (10)
    rb_exiting = False
    if not is_carplay and b8 == 0x43 and prev is not None and prev[0] == 10 and dist_valid:
      entering = (prev[1] in TBT_STOCK_ROUNDABOUT_TYPES
                  and prev[2] <= TBT_ROUNDABOUT_ENTRY_MAX_M
                  and link_class == TBT_ROUNDABOUT_LINK_CLASS)
      exiting = prev[1] == 0x43 and raw_dist_m < prev[2] + TBT_ROUNDABOUT_NEW_TURN_JUMP_M
      if raw_dist_m <= TBT_ROUNDABOUT_EXIT_MAX_M and (entering or exiting):
        lbl, direction, ti = ("회전교차로", "roundabout", 10)
        rb_exiting = True
    self.roundabout_exiting = rb_exiting

    self.label = lbl
    self.direction = direction
    self.turn_info = ti
    self.next_dist_m = round(next_dist_m, 1)

    if dist_valid:
      key = (ti, b8, int(round(raw_dist_m)), is_carplay)
      if key != prev:
        stepped_down = prev is not None and prev[:2] == key[:2] and prev[2] > key[2]
        bias = self._stock_tbt_bias(raw_dist_m, self._v_ego_ms) if (stepped_down and not is_carplay) else 0.0
        self._anchor_key = key
        self._anchor_dist_m = raw_dist_m + bias
        self._anchor_odo_m = self._total_dist_m
      self._last_raw_dist_m = raw_dist_m
      self._last_step_m = step_m
      self.update_odometry(self._total_dist_m, self._v_ego_ms)
    else:
      self._anchor_key = None
      self.dist_m = 0.0
    return True

  def is_explicit_fresh(self, now: float) -> bool:
    return self.last_rx_mono > 0.0 and (now - self.last_rx_mono) <= TBT_TIMEOUT_S

  def to_dict(self, now: float) -> dict[str, Any]:
    fresh = self.last_rx_mono > 0.0 and (now - self.last_rx_mono) <= 4.0
    explicit_live = self.is_explicit_fresh(now)
    active = fresh and not self._pending and self.turn_info > 0 and self.direction not in ("none", "reroute")
    return {
      "received": self.rx_count > 0,
      "fresh": fresh,
      "active": active,
      "rx_count": self.rx_count,
      "code": f"0x{self.last_code:02X}" if self.rx_count > 0 else "",
      "display_type": self.last_code if fresh else 0,
      "label": self.label if fresh else "",
      "direction": self.direction if fresh else "none",
      "turn_info": self.turn_info if (fresh and not self._pending) else 0,
      "dist_m": round(max(0.0, self.dist_m), 1) if (fresh and not self._pending) else 0.0,
      "next_dist_m": round(max(0.0, self.next_dist_m), 1) if (fresh and not self._pending) else 0.0,
      "mode": self.mode or ("stock" if self.rx_count > 0 else ""),
      "is_carplay": bool(self.is_carplay) if fresh else False,
      "roundabout_exiting": bool(self.roundabout_exiting) if (fresh and not self._pending) else False,
      "turn_source": 1 if explicit_live else 0,
      "last_hex": self.last_hex,
    }


class Ev4LaneCamDecoder:
  """Decodes EV4 OEM camera lane-line types (0x161 Bus 2) & lane quality/departure (0x1B5 Bus 0)."""

  def __init__(self) -> None:
    self.left_raw: int = 0
    self.right_raw: int = 0
    self.left_style: str = "none"   # "none"|"dashed"|"solid_white"|"solid_yellow"|"dashed_yellow"|"blue_solid"|"blue_dashed"|"undecided"
    self.right_style: str = "none"
    self._left_style_362: str = "none"
    self._right_style_362: str = "none"
    self._left_type_362: int = 0
    self._right_type_362: int = 0
    self._left_color_362: int = 0
    self._right_color_362: int = 0
    self._left_conf_362: int = 0
    self._right_conf_362: int = 0
    self.centerline: int = 0
    self.hba_icon: int = 0
    self.left_qual: int = 0
    self.right_qual: int = 0
    self.left_depart: int = 0
    self.right_depart: int = 0
    # EV4 ADRV_0x1ea byte 15: current ego lane & total road lanes (1 <= lane <= count < 15)
    self.current_lane: int = 0
    self.lane_count: int = 0
    self._ts_161: float = 0.0
    self._ts_362: float = 0.0
    self._ts_1b5: float = 0.0
    self._ts_1ea_lane: float = 0.0

  @staticmethod
  def _decode_362_side(ltype: int, lcol: int) -> str:
    # Hyundai/Kia CAN-FD CAM_0x362:
    #   ltype: 0=dashed, 1=solid, 2=undecided, 3=road_edge, 4=DLM_inner_solid,
    #          5=DLM_inner_dashed, 6=DLM_inner_undecided, 7=botts_dots, 8=barrier
    #   lcol:  0=none, 1=white, 2=yellow, 3=blue (Korea bus-only lane)
    if lcol == 0:
      if ltype in (1, 3, 4, 8):
        return "solid_white"
      if ltype in (2, 6):
        return "undecided"
      return "none"
    if lcol == 3:
      # Korean bus-only lane (blue): separate dashed vs solid so BOTH can be blocked by law guard!
      return "blue_dashed" if ltype in (0, 5) else "blue_solid"
    if lcol == 2:
      if ltype in (0, 5):
        return "dashed_yellow"
      if ltype in (2, 6):
        return "undecided"
      return "solid_yellow"
    # White (or other valid non-yellow/non-blue)
    if ltype in (0, 5):
      return "dashed"
    if ltype in (2, 6):
      return "undecided"
    return "solid_white"

  def update_1ea_lane_pos(self, packed_b15: int, now: float | None = None) -> None:
    t = time.monotonic() if now is None else float(now)
    lane = (int(packed_b15) >> 4) & 0xF
    count = int(packed_b15) & 0xF
    if 1 <= lane <= count < 15:
      self.current_lane = lane
      self.lane_count = count
      self._ts_1ea_lane = t
    else:
      self.current_lane = 0
      self.lane_count = 0
      self._ts_1ea_lane = 0.0

  def update_161_decoded(
    self,
    *,
    left_raw: int,
    right_raw: int,
    centerline: int = 0,
    hba_icon: int = 0,
    now: float | None = None,
  ) -> None:
    t = time.monotonic() if now is None else float(now)
    self.left_raw = int(left_raw)
    self.right_raw = int(right_raw)
    self.left_style = CCNC_LANE_STYLE_MAP.get(self.left_raw, "none")
    self.right_style = CCNC_LANE_STYLE_MAP.get(self.right_raw, "none")
    self.centerline = int(centerline)
    self.hba_icon = int(hba_icon)
    self._ts_161 = t

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    t = time.monotonic() if now is None else float(now)
    n = len(dat)
    if addr == 0x362 and src in (0, 1, 2) and n >= 7:
      # EV4 Bus 1 CAM_0x362: exact lane type (0/5=dashed, 1/4=solid, 2/6=undecided, 3/8=edge/barrier) + color (1=white, 2=yellow, 3=blue)
      b5, b6 = dat[5], dat[6]
      lt, rt = b5 & 0x0F, (b5 >> 4) & 0x0F
      lc, rc = b6 & 0x0F, (b6 >> 4) & 0x0F
      self._left_type_362 = lt
      self._right_type_362 = rt
      self._left_color_362 = lc
      self._right_color_362 = rc
      if n >= 8:
        b7 = dat[7]
        self._left_conf_362 = b7 & 0x03
        self._right_conf_362 = (b7 >> 4) & 0x03
      self._left_style_362 = self._decode_362_side(lt, lc)
      self._right_style_362 = self._decode_362_side(rt, rc)
      self._ts_362 = t
      return True
    if addr == 0x161 and src in (0, 2) and n >= 16:
      val = int.from_bytes(dat[:16], "little")
      hba = (val >> 33) & 0x7
      cl = (val >> 64) & 0x3
      ll = (val >> 80) & 0xF
      lr = (val >> 90) & 0xF
      self.update_161_decoded(left_raw=ll, right_raw=lr, centerline=cl, hba_icon=hba, now=t)
      return True
    if addr == 0x1B5 and src == 0 and n >= 16:
      self.left_qual = dat[3] & 0x7
      self.left_depart = (dat[3] >> 3) & 0x3
      self.right_qual = dat[12] & 0x7
      self.right_depart = (dat[12] >> 3) & 0x3
      self._ts_1b5 = t
      return True
    if addr == 0x1EA and src in (0, 2) and n == 32:
      self.update_1ea_lane_pos(dat[15], now=t)
      return True
    return False

  def to_dict(self, now: float) -> dict[str, Any]:
    fresh_161 = self._ts_161 > 0.0 and (now - self._ts_161) <= 1.2
    fresh_362 = self._ts_362 > 0.0 and (now - self._ts_362) <= 1.2
    fresh_1b5 = self._ts_1b5 > 0.0 and (now - self._ts_1b5) <= 1.2
    fresh_1ea_lane = self._ts_1ea_lane > 0.0 and (now - self._ts_1ea_lane) <= 0.5 and (1 <= self.current_lane <= self.lane_count < 15)
    ls_161 = self.left_style if fresh_161 else "none"
    rs_161 = self.right_style if fresh_161 else "none"
    ls = self._left_style_362 if (fresh_362 and self._left_style_362 != "none") else ls_161
    rs = self._right_style_362 if (fresh_362 and self._right_style_362 != "none") else rs_161
    cur_lane = self.current_lane if fresh_1ea_lane else 0
    tot_lanes = self.lane_count if fresh_1ea_lane else 0
    return {
      "available": bool(fresh_161 or fresh_362 or fresh_1b5 or fresh_1ea_lane),
      "left_style": ls,
      "right_style": rs,
      "left_solid": ls in ("solid_white", "solid_yellow", "blue_solid"),
      "right_solid": rs in ("solid_white", "solid_yellow", "blue_solid"),
      "left_yellow": ls in ("solid_yellow", "dashed_yellow"),
      "right_yellow": rs in ("solid_yellow", "dashed_yellow"),
      "left_blue": ls in ("blue_solid", "blue_dashed"),
      "right_blue": rs in ("blue_solid", "blue_dashed"),
      "left_undecided": ls == "undecided",
      "right_undecided": rs == "undecided",
      "left_type": self._left_type_362 if fresh_362 else 0,
      "right_type": self._right_type_362 if fresh_362 else 0,
      "left_color": self._left_color_362 if fresh_362 else 0,
      "right_color": self._right_color_362 if fresh_362 else 0,
      "left_conf": self._left_conf_362 if fresh_362 else 0,
      "right_conf": self._right_conf_362 if fresh_362 else 0,
      "left_raw": self.left_raw if fresh_161 else 0,
      "right_raw": self.right_raw if fresh_161 else 0,
      "centerline": self.centerline if fresh_161 else 0,
      "hba_icon": self.hba_icon if fresh_161 else 0,
      "left_qual": self.left_qual if fresh_1b5 else 0,
      "right_qual": self.right_qual if fresh_1b5 else 0,
      "fresh_1b5": fresh_1b5,
      "left_depart": self.left_depart if fresh_1b5 else 0,
      "right_depart": self.right_depart if fresh_1b5 else 0,
      "current_lane": cur_lane,
      "lane_count": tot_lanes,
      "lane_pos_valid": fresh_1ea_lane,
      "lane_pos_label": f"{cur_lane}/{tot_lanes}차로" if fresh_1ea_lane else "",
    }


class Ev4TsrDecoder:
  """Decodes EV4 Front Camera TSR (0x1FA Bus 0), CCNC Speed/Signs/Faults (0x162 Bus 2), and 0x380 Section Alert."""

  def __init__(self) -> None:
    self.speed_limit_1fa: int = 0
    self.speed_limit_162: int = 0
    self.aux_sign_1fa: int = 0
    self.aux_sign_162: int = 0
    self.school_zone_1fa: bool = False
    self.spd_warn_1fa: bool = False
    self.sym_flash_1fa: int = 0
    self.icy_warn_1fa: bool = False
    self.sub_cond_1fa: int = 0
    self.flash_162: int = 0          # 4 = RED overspeed flash
    self.weather_162: int = 0        # 1=RAIN, 2=SNOW, 3=RAIN+SNOW
    self.fault_das_162: int = 0
    self.section_alert_380: bool = False
    self.warn_code_380: int = 0
    self.speed_limit_380: int = 0
    self._school_380_until: float = 0.0
    self._ts_1fa: float = 0.0
    self._ts_162: float = 0.0
    self._ts_380: float = 0.0

  @staticmethod
  def _clean_limit(raw: int) -> int:
    return int(raw) if (10 <= int(raw) <= 160) else 0

  def update_162_decoded(
    self,
    *,
    speed_limit: int = 0,
    flash: int = 0,
    signs: int = 0,
    weather: int = 0,
    fault_das: int = 0,
    now: float | None = None,
  ) -> None:
    t = time.monotonic() if now is None else float(now)
    self.speed_limit_162 = self._clean_limit(speed_limit)
    self.flash_162 = int(flash)
    self.aux_sign_162 = int(signs)
    self.weather_162 = int(weather)
    self.fault_das_162 = int(fault_das)
    self._ts_162 = t

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    t = time.monotonic() if now is None else float(now)
    n = len(dat)
    if addr == 0x1FA and src == 0 and n >= 21:
      val = int.from_bytes(dat[:21], "little")
      self.speed_limit_1fa = self._clean_limit((val >> 33) & 0xFF)
      self.sub_cond_1fa = (val >> 49) & 0xF
      self.spd_warn_1fa = ((val >> 124) & 0x3) == 1
      self.icy_warn_1fa = ((val >> 126) & 0x3) == 1
      self.sym_flash_1fa = (val >> 128) & 0x7
      self.aux_sign_1fa = (val >> 149) & 0x1F
      self.school_zone_1fa = ((val >> 154) & 0x3) == 1
      self._ts_1fa = t
      return True
    if addr == 0x162 and src in (0, 2) and n >= 32:
      val = int.from_bytes(dat[:32], "little")
      self.update_162_decoded(
        speed_limit=(val >> 32) & 0xFF,
        flash=(val >> 28) & 0xF,
        signs=(val >> 40) & 0xFF,
        weather=(val >> 48) & 0xF,
        fault_das=(val >> 246) & 0x7,
        now=t,
      )
      return True
    if addr == 0x380 and src == 1 and n == 24:
      # EV4 A-CAN 0x380 (24B on Bus 1): byte 10 == 0x10 exact section-enforcement alert, byte 12 == cluster limit.
      # Exclude Bus 0 8-byte 0x380 and non-0x10 warning codes (e.g. 0x1b).
      warn_code = int(dat[10])
      lim_380 = self._clean_limit(dat[12])
      self.warn_code_380 = warn_code
      self.section_alert_380 = (warn_code == EV4_NAVI_STATUS_SECTION_ALERT)
      self.speed_limit_380 = lim_380
      if lim_380 == 30:
        self._school_380_until = t + EV4_NAVI_SCHOOL_ZONE_HOLD_S
      elif lim_380 > 30:
        self._school_380_until = 0.0
      self._ts_380 = t
      return True
    return False

  def to_dict(self, now: float, *, on_controlled_access: bool = False) -> dict[str, Any]:
    fresh_1fa = self._ts_1fa > 0.0 and (now - self._ts_1fa) <= 2.5
    fresh_162 = self._ts_162 > 0.0 and (now - self._ts_162) <= 2.5
    fresh_380 = self._ts_380 > 0.0 and (now - self._ts_380) <= 2.5
    lim_1fa = self.speed_limit_1fa if fresh_1fa else 0
    lim_162 = self.speed_limit_162 if fresh_162 else 0
    eff_limit = lim_1fa if lim_1fa > 0 else lim_162
    aux_code = (self.aux_sign_1fa if (fresh_1fa and self.aux_sign_1fa > 0) else (self.aux_sign_162 if fresh_162 else 0))
    school_380 = bool(fresh_380 and not on_controlled_access and now <= self._school_380_until)
    school_zone = bool((fresh_1fa and self.school_zone_1fa) or aux_code == 2 or school_380)
    aux_label = "어린이보호" if school_zone else TSR_AUX_SIGN_MAP.get(aux_code, "")
    weather_code = (self.weather_162 if (fresh_162 and self.weather_162 > 0) else (self.sub_cond_1fa if (fresh_1fa and self.sub_cond_1fa in (1, 2, 3)) else 0))
    weather_label = TSR_WEATHER_MAP.get(weather_code, "")
    overspeed_flash = bool((fresh_162 and self.flash_162 == 4) or (fresh_1fa and (self.spd_warn_1fa or self.sym_flash_1fa == 1)))
    return {
      "available": bool(fresh_1fa or fresh_162 or fresh_380),
      "speed_limit_kph": eff_limit,
      "aux_sign_code": int(aux_code),
      "aux_sign_label": aux_label,
      "school_zone": school_zone,
      "school_zone_380": school_380,
      "weather_code": int(weather_code),
      "weather_label": weather_label,
      "overspeed_flash": overspeed_flash,
      "icy_warn": bool(fresh_1fa and self.icy_warn_1fa),
      "fault_das": int(self.fault_das_162) if fresh_162 else 0,
      "sensor_blocked": bool(fresh_162 and self.fault_das_162 in (2, 3, 4)),
      "section_alert": bool(fresh_380 and self.section_alert_380),
      "section_limit_380": self.speed_limit_380 if fresh_380 else 0,
      "warn_code_380": self.warn_code_380 if fresh_380 else 0,
    }


class Ev4ChassisMonitor:
  """Decodes EV4 100 Hz IMU G-force (0x04A), ESP brake pressure & TCS (0x060), and 4-wheel axle slip (0x0A0)."""

  def __init__(self) -> None:
    self.lat_g: float = 0.0
    self.long_g: float = 0.0
    self.yaw_rate_dps: float = 0.0
    self.roll_rate_dps: float = 0.0
    self.brake_pressure_bar: float = 0.0
    self.tcs_state: int = 0           # 0=On, 1=Off, 5=Limited
    self.brake_light: bool = False    # 0x175 TCS.BrakeLight (includes regen decel lights!)
    self.epb_active: bool = False     # 0x175 TCS.ESC_PrkBrkActvSta (Electronic Parking Brake)
    self.ambient_dark: bool = False   # 0x2BA FR_CMR_04_40ms.IFSref_ILLAmbtSta (>=1 = night/dark)
    self.whl_fl_kph: float = 0.0
    self.whl_fr_kph: float = 0.0
    self.whl_rl_kph: float = 0.0
    self.whl_rr_kph: float = 0.0
    # 0x0A0 Byte 7 bits 60..63 (verified on real Kia EV4 rlogs: 0=standstill, 1=forward, 2=reverse)
    self.wheel_dir_rl: int = 0
    self.wheel_dir_rr: int = 0
    self._gear_str: str = "park"
    self.axle_slip_pct: float = 0.0
    self._steer_deg: float = 0.0
    self._icy_warn: bool = False
    self._slip_start_mono: float = 0.0
    self._slip_hold_until: float = 0.0
    self.slip_event_count: int = 0
    self._prev_slip_active: bool = False
    self._ts_04a: float = 0.0
    self._ts_060: float = 0.0
    self._ts_0a0: float = 0.0
    self._ts_175: float = 0.0
    self._ts_2ba: float = 0.0
    self.wiper_active: bool = False   # 0x3D7 EV4_WIPER_MOTOR_STATUS (dat[4] bit 2 == 0 sweeping)
    self.wiper_stage: int = 0         # 0x3D7 dat[5] wiper stage
    self._wiper_wet_until: float = 0.0
    self._ts_3d7: float = 0.0

  def update_context(self, *, steer_deg: float = 0.0, icy_warn: bool = False, gear_str: str = "") -> None:
    self._steer_deg = float(steer_deg)
    self._icy_warn = bool(icy_warn)
    if gear_str:
      self._gear_str = str(gear_str)

  @property
  def wheel_dir(self) -> str:
    if self.wheel_dir_rl == 2 and self.wheel_dir_rr == 2:
      return "reverse"
    if self.wheel_dir_rl == 1 and self.wheel_dir_rr == 1:
      return "forward"
    return "standstill"

  @property
  def wheel_rollback(self) -> bool:
    return bool(
      self.wheel_dir_rl == 2
      and self.wheel_dir_rr == 2
      and self._gear_str in ("drive", "neutral", "low", "sport", "eco")
    )

  def _eval_slip(self, now: float) -> None:
    front_avg = 0.5 * (self.whl_fl_kph + self.whl_fr_kph)
    rear_avg = 0.5 * (self.whl_rl_kph + self.whl_rr_kph)
    if rear_avg >= SLIP_MIN_SPEED_KPH:
      pct = abs(front_avg - rear_avg) / rear_avg * 100.0
    else:
      pct = 0.0
    self.axle_slip_pct = round(pct, 2)
    thresh = SLIP_STRAIGHT_PCT if abs(self._steer_deg) < 25.0 else SLIP_CORNER_PCT
    raw_slip = (pct >= thresh) or (self.tcs_state == 5)
    if raw_slip:
      if self._slip_start_mono <= 0.0:
        self._slip_start_mono = now
      if (now - self._slip_start_mono) >= SLIP_SUSTAIN_S or self.tcs_state == 5:
        self._slip_hold_until = now + SLIP_LATCH_HOLD_S
    else:
      self._slip_start_mono = 0.0

    active = (now < self._slip_hold_until) or self._icy_warn
    if active and not self._prev_slip_active:
      self.slip_event_count += 1
    self._prev_slip_active = active

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    if src != 0:
      return False
    t = time.monotonic() if now is None else float(now)
    n = len(dat)
    if addr == 0x04A and n >= 26:
      # IMU_01_10ms: YawRt@64(16), LatAccel@80(16), LongAccel@96(16), RollRt@192(16)
      yaw_raw = int.from_bytes(dat[8:10], "little")
      lat_raw = int.from_bytes(dat[10:12], "little")
      lng_raw = int.from_bytes(dat[12:14], "little")
      rol_raw = int.from_bytes(dat[24:26], "little")
      yaw = yaw_raw * 0.005 - 163.84
      lat = lat_raw * 0.000127465 - 4.17677312
      lng = lng_raw * 0.000127465 - 4.17677312
      rol = rol_raw * 0.005 - 163.84
      # Light EMA (alpha=0.25 at 100 Hz -> ~25ms settling, silky smooth for HUD & telemetry)
      if self._ts_04a <= 0.0 or (t - self._ts_04a) > 0.5:
        self.lat_g, self.long_g, self.yaw_rate_dps, self.roll_rate_dps = lat, lng, yaw, rol
      else:
        self.lat_g += 0.25 * (lat - self.lat_g)
        self.long_g += 0.25 * (lng - self.long_g)
        self.yaw_rate_dps += 0.25 * (yaw - self.yaw_rate_dps)
        self.roll_rate_dps += 0.25 * (rol - self.roll_rate_dps)
      self._ts_04a = t
      return True
    if addr == 0x060 and n >= 18:
      val = int.from_bytes(dat[:18], "little")
      self.tcs_state = (val >> 42) & 0x7
      # Calibrated against Kia EV4 logs: raw ESP_STATUS.BRAKE_PRESSURE is 0.1 bar/LSB (AVH ~12.1 bar, hard brake ~33.7 bar)
      self.brake_pressure_bar = ((val >> 128) & 0x7FF) * 0.1
      self._ts_060 = t
      return True
    if addr == 0x175 and n >= 11:
      # TCS: BrakeLight@74(2), ESC_PrkBrkActvSta@86(2)
      self.brake_light = ((dat[9] >> 2) & 0x3) == 1
      self.epb_active = ((dat[10] >> 6) & 0x3) == 1
      self._ts_175 = t
      return True
    if addr == 0x2BA and n >= 4:
      # FR_CMR_04_40ms: IFSref_ILLAmbtSta@30(2) -> 0=daylight, >=1=night/dark ambient (OEM IFS sensor)
      self.ambient_dark = ((dat[3] >> 6) & 0x3) >= 1
      self._ts_2ba = t
      return True
    if addr == 0x0A0 and n >= 16:
      b7 = dat[7]
      self.wheel_dir_rl = (b7 >> 4) & 0x3
      self.wheel_dir_rr = (b7 >> 6) & 0x3
      self.whl_fl_kph = (int.from_bytes(dat[8:10], "little") & 0x3FFF) * 0.03125
      self.whl_fr_kph = (int.from_bytes(dat[10:12], "little") & 0x3FFF) * 0.03125
      self.whl_rl_kph = (int.from_bytes(dat[12:14], "little") & 0x3FFF) * 0.03125
      self.whl_rr_kph = (int.from_bytes(dat[14:16], "little") & 0x3FFF) * 0.03125
      self._ts_0a0 = t
      self._eval_slip(t)
      return True
    if addr == 0x3D7 and n >= 6:
      # EV4_WIPER_MOTOR_STATUS (Bus 0, 5 Hz): dat[4] bit 2 == 0 active/sweeping, == 1 parked; dat[5] stage.
      # Reject all-zero uninitialized buffers so empty frames cannot falsely trigger wiper_active.
      if not any(dat[:6]):
        return False
      sweeping = ((dat[4] >> 2) & 0x1) == 0
      self.wiper_active = sweeping
      self.wiper_stage = int(dat[5])
      if sweeping:
        self._wiper_wet_until = t + WIPER_WET_HOLD_S
      self._ts_3d7 = t
      return True
    return False

  def to_dict(self, now: float) -> dict[str, Any]:
    fresh_imu = self._ts_04a > 0.0 and (now - self._ts_04a) <= 1.0
    fresh_esp = self._ts_060 > 0.0 and (now - self._ts_060) <= 1.0
    fresh_whl = self._ts_0a0 > 0.0 and (now - self._ts_0a0) <= 1.0
    fresh_tcs = self._ts_175 > 0.0 and (now - self._ts_175) <= 1.0
    fresh_2ba = self._ts_2ba > 0.0 and (now - self._ts_2ba) <= 2.0
    fresh_3d7 = self._ts_3d7 > 0.0 and (now - self._ts_3d7) <= 2.0
    slip_active = bool((fresh_whl and now < self._slip_hold_until) or self._icy_warn)
    return {
      "available": bool(fresh_imu or fresh_esp or fresh_whl or fresh_tcs or fresh_3d7),
      "imu_available": fresh_imu,
      "lat_g": round(self.lat_g, 3) if fresh_imu else 0.0,
      "long_g": round(self.long_g, 3) if fresh_imu else 0.0,
      "yaw_rate_dps": round(self.yaw_rate_dps, 2) if fresh_imu else 0.0,
      "roll_rate_dps": round(self.roll_rate_dps, 2) if fresh_imu else 0.0,
      "brake_bar": round(self.brake_pressure_bar, 1) if fresh_esp else 0.0,
      "tcs_state": self.tcs_state if fresh_esp else 0,
      "tcs_available": fresh_tcs,
      "brake_light": bool(fresh_tcs and self.brake_light),
      "epb_active": bool(fresh_tcs and self.epb_active),
      "ambient_dark_available": fresh_2ba,
      "ambient_dark": bool(fresh_2ba and self.ambient_dark),
      "wiper_available": fresh_3d7,
      "wiper_active": bool(fresh_3d7 and self.wiper_active),
      "wiper_wet_road": bool(fresh_3d7 and (self.wiper_active or now < self._wiper_wet_until)),
      "wiper_stage": self.wiper_stage if fresh_3d7 else 0,
      "axle_slip_pct": self.axle_slip_pct if fresh_whl else 0.0,
      "slip_active": slip_active,
      "slip_events": self.slip_event_count,
      "wheel_dir_rl": self.wheel_dir_rl if fresh_whl else 0,
      "wheel_dir_rr": self.wheel_dir_rr if fresh_whl else 0,
      "wheel_dir": self.wheel_dir if fresh_whl else "standstill",
      "wheel_rollback": bool(fresh_whl and self.wheel_rollback),
    }


class Ev4MultiRadarTracker:
  """Verified Kia EV4 Bus 1 multi-object radar tracker (0x3A5..0x3C4 front + 0x235..0x248 corner).

  Empirically calibrated against EV4 SCC_CONTROL (0x1A0) ground-truth lead on real driving logs:
  - 0x3A5..0x3C4: d_diff med=-0.10m, v_diff med=0.00 m/s, y_lat med=0.00m
  - 0x235..0x248: d_diff med=+0.10m, v_diff med=0.00 m/s, y_lat med=+0.10m
  Provides:
  1) Strict-guard anticipatory Cut-in detection (inward lateral velocity + persistence + moving filter)
  2) Adjacent left/right lane slow-lead & close-blocking telemetry for Auto Overtake anti-futile guard
  """

  def __init__(self) -> None:
    # addr -> [d_rel, y_rel, v_rel, qual, v_lat, streak, ts_mono, src_tag, peak_abs_y, inward_streak]
    self._tracks: dict[int, list[Any]] = {}
    # Curve-compensated lane-frame tracking per addr: addr -> [peak_y_lane, inward_streak_lane, prev_y_lane, last_eval_t]
    self._lane_track_hist: dict[int, list[float]] = {}
    self._last_rx_mono: float = 0.0
    self._cutin_latch_until: float = 0.0
    self._cutin_latch_data: dict[str, Any] | None = None
    self._cutin_latch_addr: int | None = None

  def get_cluster_front_side_corners(
    self,
    now: float,
    *,
    v_ego_ms: float,
    yaw_rate_dps: float = 0.0,
    front_lead_d_m: float | None = None,
    front_lead_y_m: float | None = None,
  ) -> dict[str, tuple[float, float]]:
    """Read-only display helper: return closest eligible Bus-1 0x235..0x248 corner tracks for empty LF/RF cluster slots."""
    if self._last_rx_mono <= 0.0 or not (0.0 <= (now - self._last_rx_mono) <= 0.25):
      return {}
    if not math.isfinite(v_ego_ms):
      return {}
    yaw_dps = yaw_rate_dps if math.isfinite(yaw_rate_dps) else 0.0
    curv = (math.radians(yaw_dps) / max(v_ego_ms, 5.0)) if v_ego_ms >= 5.0 else 0.0
    # Skip corner slot fill on sharp curves/ramps (R < ~222m) where parabolic lane sagitta is inaccurate.
    if abs(curv) > 0.0045:
      return {}
    front_d_ok = front_lead_d_m if (front_lead_d_m is not None and math.isfinite(front_lead_d_m)) else None
    front_y_ok = (
      float(front_lead_y_m)
      if (front_lead_y_m is not None and math.isfinite(front_lead_y_m) and abs(front_lead_y_m) <= 6.0)
      else 0.0
    )
    best: dict[str, tuple[float, float]] = {}
    for rec in self._tracks.values():
      d_rel, y_rel, v_rel, _qual, _vlat, streak, ts_mono, src_tag = rec[:8]
      if src_tag != "corner":
        continue
      if not (0.0 <= (now - ts_mono) <= 0.20):
        continue
      if streak < 3:
        continue
      if not (5.0 < d_rel <= 60.0):
        continue
      if not (math.isfinite(v_rel) and (v_ego_ms + v_rel) > 2.0):
        continue
      abs_y = abs(y_rel)
      if not (2.0 <= abs_y <= 5.0):
        continue
      y_lane = y_rel - (0.5 * curv * d_rel * d_rel)
      if (y_rel * y_lane) <= 0.0 or not (1.8 <= abs(y_lane) < 3.5):
        continue
      if (
        front_d_ok is not None
        and abs(d_rel - front_d_ok) <= 4.0
        and abs(y_rel - front_y_ok) <= 1.5
      ):
        continue
      side = "LF" if y_rel > 0.0 else "RF"
      prev = best.get(side)
      if prev is None or d_rel < prev[0]:
        best[side] = (round(d_rel, 1), round(abs_y, 1))
    return best

  def has_cutin_activity(self, now: float) -> bool:
    if self._cutin_latch_data is not None and now <= self._cutin_latch_until:
      return True
    for rec in self._tracks.values():
      if rec[5] >= 3 and 2.0 <= rec[0] <= 40.0 and abs(rec[1]) <= 2.8:
        in_strk = int(rec[9]) if len(rec) > 9 else 0
        if in_strk >= 1:
          return True
    return False

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    if src != 1 or len(dat) < 16:
      return False

    d_rel: float
    y_rel: float
    v_rel: float
    qual: int
    src_tag: str
    tracks = self._tracks

    if 0x3A5 <= addr <= 0x3C4:
      vcnt = dat[5]
      valid2 = (dat[3] >> 3) & 3
      # Verified on EV4 114k Bus-1 frames: VALID2==0 with stale vcnt>12 marks expired ghost tracks (keep v2 in 1,2)
      if vcnt <= 12 or valid2 == 0:
        if addr in tracks:
          del tracks[addr]
        return False
      w = int.from_bytes(dat[7:13], "little")
      d_rel = ((w >> 7) & 0x1FFF) * 0.05
      lr_v = (w >> 20) & 0xFFF
      if lr_v & 0x800:
        lr_v -= 0x1000
      y_rel = lr_v * 0.05
      vr = (w >> 32) & 0x3FFF
      if vr & 0x2000:
        vr -= 0x4000
      v_rel = vr * 0.01
      if not (1.0 <= d_rel <= 120.0 and -12.0 <= y_rel <= 12.0):
        if addr in tracks:
          del tracks[addr]
        return False
      qual = vcnt
      src_tag = "front"
    elif 0x235 <= addr <= 0x248:
      qual = dat[3] & 0x7F
      # Verified on EV4 160k Bus-1 frames: byte 5 TRACK_ID==0 is empty slot (255 is valid when qual>0)
      if qual < 35 or dat[4] < 4 or dat[5] == 0:
        if addr in tracks:
          del tracks[addr]
        return False
      w = int.from_bytes(dat[8:13], "little")
      d_rel = (w & 0x1FFF) * 0.05
      y_rel = ((w >> 14) & 0xFFF) * 0.05 - 102.4
      v_rel = ((w >> 27) & 0xFFF) * 0.05 - 100.0
      if not (v_rel > -99.0 and 0.5 <= d_rel <= 80.0 and -12.0 <= y_rel <= 12.0):
        if addr in tracks:
          del tracks[addr]
        return False
      src_tag = "corner"
    else:
      return False

    t = time.monotonic() if now is None else float(now)
    self._last_rx_mono = t
    prev = tracks.get(addr)
    if prev is not None:
      dt = t - prev[6]
      prev_y = prev[1]
      if 0.015 <= dt <= 0.35 and abs(d_rel - prev[0]) <= 3.5 and abs(y_rel - prev_y) <= 1.5:
        inst_vlat = (y_rel - prev_y) / dt
        if inst_vlat > 4.0:
          inst_vlat = 4.0
        elif inst_vlat < -4.0:
          inst_vlat = -4.0
        v_lat = 0.65 * prev[4] + 0.35 * inst_vlat
        streak = prev[5] + 1
        if streak > 200:
          streak = 200
        # Track recent outward lateral peak & sustained inward streak (gentle 2.0s decay so steady cut-ins keep travel)
        abs_y = -y_rel if y_rel < 0.0 else y_rel
        prev_inward_streak = int(prev[9]) if len(prev) > 9 else 0
        if (y_rel * prev_y) >= 0.0:
          v_in_raw = (-v_lat if y_rel > 0.0 else v_lat) if abs_y > 1e-3 else 0.0
          if v_in_raw >= 0.25:
            inward_streak = prev_inward_streak + 1
            if inward_streak > 50:
              inward_streak = 50
            peak_abs_y = max(prev[8], abs_y)
          elif v_in_raw <= -0.25:
            inward_streak = 0
            decay = min(1.0, dt / 0.45)
            peak_abs_y = max(abs_y, prev[8] + (abs_y - prev[8]) * decay)
          else:
            inward_streak = max(0, prev_inward_streak - 1)
            decay = min(1.0, dt / 2.0)
            peak_abs_y = max(abs_y, prev[8] + (abs_y - prev[8]) * decay)
        else:
          inward_streak = 0
          peak_abs_y = abs_y
      else:
        v_lat = 0.0
        streak = 1
        peak_abs_y = -y_rel if y_rel < 0.0 else y_rel
        inward_streak = 0
      prev[0] = d_rel
      prev[1] = y_rel
      prev[2] = v_rel
      prev[3] = qual
      prev[4] = v_lat
      prev[5] = streak
      prev[6] = t
      prev[7] = src_tag
      prev[8] = peak_abs_y
      if len(prev) > 9:
        prev[9] = inward_streak
      else:
        prev.append(inward_streak)
    else:
      tracks[addr] = [d_rel, y_rel, v_rel, qual, 0.0, 1, t, src_tag, -y_rel if y_rel < 0.0 else y_rel, 0]
    return True

  def evaluate(
    self,
    now: float,
    *,
    v_ego_ms: float,
    steer_deg: float,
    yaw_rate_dps: float,
    left_blinker: bool,
    right_blinker: bool,
  ) -> dict[str, Any]:
    stale_cut = now - 0.40
    dead = [k for k, v in self._tracks.items() if float(v[6]) < stale_cut]
    for k in dead:
      del self._tracks[k]
      self._lane_track_hist.pop(k, None)
    for k in list(self._lane_track_hist.keys()):
      if k not in self._tracks:
        del self._lane_track_hist[k]

    available = self._last_rx_mono > 0.0 and (now - self._last_rx_mono) <= 1.0
    curv = (math.radians(yaw_rate_dps) / max(v_ego_ms, 5.0)) if v_ego_ms >= 5.0 else 0.0
    # Support straight roads, city merges (>=12 km/h), and gentle highway/urban curves (<=18 deg & <=0.0040 curv)
    # using curve-compensated lane-frame tracking so parallel cars on curves never false-trigger.
    abs_steer = abs(steer_deg)
    abs_curv = abs(curv)
    road_ok = abs_steer <= 18.0 and abs_curv <= 0.0040
    is_curved = abs_steer > 10.0 or abs_curv > 0.0020
    allow_cutin = bool(available and v_ego_ms >= 3.3 and road_ok and not left_blinker and not right_blinker)

    best_cutin: dict[str, Any] | None = None
    best_cutin_addr: int | None = None
    left_slow_d = 0.0
    left_slow_v_kph = 0.0
    left_slow_v_rel = 0.0
    left_slow_abs_y = 0.0
    left_closest_d = 0.0
    left_closest_v_kph = 0.0
    left_close = False
    left_ttc_unsafe = False
    left_tracks: list[tuple[float, float, float, float]] = []
    left_mutual = False
    left_mutual_d = 0.0
    left_mutual_vin = 0.0
    left_pass_through = False
    right_slow_d = 0.0
    right_slow_v_kph = 0.0
    right_slow_v_rel = 0.0
    right_slow_abs_y = 0.0
    right_closest_d = 0.0
    right_closest_v_kph = 0.0
    right_close = False
    right_ttc_unsafe = False
    right_tracks: list[tuple[float, float, float, float]] = []
    right_mutual = False
    right_mutual_d = 0.0
    right_mutual_vin = 0.0
    right_pass_through = False
    max_left_lat_m = 0.0
    max_right_lat_m = 0.0
    min_side_gap = max(6.0, min(12.0, v_ego_ms * 0.30))
    if v_ego_ms <= 15.0:
      ttc_lim = 2.2 + (3.0 - 2.2) * (max(0.0, v_ego_ms) / 15.0)
    else:
      ttc_lim = 3.0 + (3.5 - 3.0) * min(1.0, (v_ego_ms - 15.0) / 15.0)

    for addr, rec in self._tracks.items():
      d_rel, y_rel, v_rel, qual, v_lat, streak, _ts, src_tag, peak_abs_y = rec[:9]
      inward_streak = int(rec[9]) if len(rec) > 9 else streak
      v_abs = v_ego_ms + v_rel
      # Strictly ignore stationary clutter (guardrails, bridges, parked cars) while allowing slow city cut-ins (>=6.5 km/h)
      if v_abs < 1.8:
        continue
      curv_comp = curv if abs_curv <= 0.0045 else 0.0
      y_lane = y_rel - (0.5 * curv_comp * d_rel * d_rel)
      # Curve-compensated lateral velocity (d/dt of y_lane removes gentle-curve pass-by geometric drift)
      v_lat_lane = v_lat - (curv_comp * d_rel * v_rel)
      abs_y_lane = abs(y_lane)
      v_inward = -math.copysign(1.0, y_lane) * v_lat_lane if abs_y_lane > 1e-3 else 0.0

      # Update curve-compensated lane-frame peak & sustained inward streak (eliminates curve sagitta false travel)
      lh = self._lane_track_hist.get(addr)
      if lh is None or (now - lh[3]) > 0.60 or (y_lane * lh[2]) < 0.0:
        # On fresh track entry, seed conservatively from current abs_y_lane (never trust huge stale raw peaks)
        init_peak = max(abs_y_lane, min(peak_abs_y, abs_y_lane + 0.8)) if (abs_curv <= 0.0015 and abs_y_lane <= 3.6) else abs_y_lane
        lh = [init_peak, 1.0 if v_inward >= 0.25 else 0.0, y_lane, now]
        self._lane_track_hist[addr] = lh
      else:
        dt_lh = max(0.01, now - lh[3])
        if v_inward >= 0.25:
          lh[0] = max(lh[0], abs_y_lane)
          lh[1] = min(50.0, lh[1] + 1.0)
        elif v_inward <= -0.25:
          decay_lh = min(1.0, dt_lh / 0.45)
          lh[0] = max(abs_y_lane, lh[0] + (abs_y_lane - lh[0]) * decay_lh)
          lh[1] = 0.0
        else:
          decay_lh = min(1.0, dt_lh / 2.2)
          lh[0] = max(abs_y_lane, lh[0] + (abs_y_lane - lh[0]) * decay_lh)
          lh[1] = max(0.0, lh[1] - 0.5)
        lh[2] = y_lane
        lh[3] = now

      high_q = (qual >= 20) if src_tag == "front" else (qual >= 45)

      # 1) Anticipatory Cut-in Detection (low-latency straight + gentle-curve + city >=12 km/h):
      #    (a) Standard zone (1.05..2.45m): sustained curve-compensated inward motion encroaching into our lane
      #    (b) Fast-dive outer zone (2.45..3.60m): aggressive high-speed dive-in at close range (<=18m)
      #    (c) Inner handover zone (<1.05m): keep tracking an entering vehicle until stock SCC locks onto it
      lane_travel = max(0.0, lh[0] - abs_y_lane)
      raw_travel = max(0.0, peak_abs_y - abs(y_rel))
      inward_travel = lane_travel if is_curved else max(lane_travel, raw_travel)
      eff_inward_streak = max(int(lh[1]), inward_streak if not is_curved else 0)
      max_cutin_d = (min(32.0, 26.0 / max(1.0, abs_curv / 0.0020)) if is_curved else 38.0)
      if allow_cutin and high_q and streak >= 4 and 2.5 <= d_rel <= max_cutin_d and abs_y_lane <= 3.60:
        # Reject fast-overtaking vehicles pulling away at mid-range (e.g. d=20m, v_rel=+3.8 m/s) while keeping close merges guarded
        closing_or_close = (
          (v_rel <= -0.5)
          or (v_rel <= 1.8 and d_rel < max(16.0, v_ego_ms * 1.35))
          or (d_rel < 12.0 and v_rel <= 3.0)
        )
        # Reject front-fender reflection-walk phantom cut-ins when ego overtakes an adjacent-lane car side-by-side
        pass_by_adjacent = (abs_y_lane >= 1.80 and v_rel <= -2.5 and d_rel < 9.5)
        curve_v_pad = 0.20 if is_curved else 0.0
        curve_t_pad = 0.20 if is_curved else 0.0
        v_in_req = (0.38 if (d_rel <= 14.0 and abs_y_lane <= 1.95) else 0.45) + curve_v_pad
        trv_req = 0.40 + curve_t_pad
        std_cutin = (
          1.05 <= abs_y_lane <= 2.30
          and not pass_by_adjacent
          and eff_inward_streak >= (3 if is_curved else 2)
          and inward_travel >= trv_req
          and v_inward >= v_in_req
          and (abs_y_lane - v_inward * 1.4) <= 1.15
          and closing_or_close
        )
        fast_dive_cutin = (
          (not is_curved)
          and 2.30 < abs_y_lane <= 3.60
          and 5.5 <= d_rel <= 18.0
          and v_rel <= -1.5
          and not (v_rel <= -2.5 and d_rel < 9.5 and v_inward < 2.2)
          and eff_inward_streak >= 3
          and inward_travel >= 1.20
          and v_inward >= 1.80
          and (abs_y_lane - v_inward * 1.1) <= 1.20
        )
        # Inner handover zone (<1.05m): ONLY continue tracking vehicles that genuinely originated outside our
        # lane (>= 1.35m peak lateral) with real inward travel, so normal in-lane lead cars wobbling near y=0
        # never trigger false duplicate cut-in alerts or double braking (fixes 000000b2 71x cut-in over-alerting).
        inner_origin_ok = max(float(lh[0]), float(peak_abs_y)) >= 1.35
        inner_cutin = (
          abs_y_lane < 1.05
          and inner_origin_ok
          and inward_travel >= (0.85 if is_curved else 0.70)
          and (v_inward >= (0.35 if is_curved else 0.20) or (d_rel <= 12.0 and v_inward >= -0.05))
          and closing_or_close
        )
        if std_cutin or fast_dive_cutin or inner_cutin:
          ttc_s = round(d_rel / max(0.1, -v_rel), 1) if v_rel < -0.3 else 99.0
          stage = "entering" if abs_y_lane < 1.15 else "approaching"
          # Audible/driver alert only when genuinely relevant (close or closing), preventing alert fatigue
          driver_alert = bool(
            (d_rel <= 28.0 and v_rel <= 1.2)
            or (d_rel <= 14.0 and v_rel <= 2.5)
            or (v_rel <= -1.5 and d_rel <= 36.0)
          )
          if best_cutin is None or d_rel < float(best_cutin["dist_m"]):
            best_cutin_addr = addr
            best_cutin = {
              "active": True,
              "alert": driver_alert,
              "stage": stage,
              "side": "left" if y_lane > 0.0 else "right",
              "dist_m": round(d_rel, 1),
              "v_rel_ms": round(v_rel, 2),
              "v_abs_ms": round(max(0.0, v_abs), 2),
              "v_kph": round(max(0.0, v_abs * 3.6), 1),
              "y_lat_m": round(y_lane, 2),
              "v_inward_ms": round(v_inward, 2),
              "ttc_s": ttc_s,
              "source": src_tag,
            }

      # 2) Adjacent Left / Right Lane Monitoring for 4-Zone Side Shield, 3-Lane Tactical Map & Target-Lane TTC
      if streak >= 3 and 1.65 <= abs_y_lane <= 5.2:
        is_left = y_lane > 0.0
        vk = max(0.0, v_abs * 3.6)
        if 0.5 <= d_rel <= 95.0:
          if is_left:
            left_tracks.append((d_rel, vk, v_rel, abs_y_lane))
          else:
            right_tracks.append((d_rel, vk, v_rel, abs_y_lane))
        # Velocity-aware close-blocking (0.5..7m always blocks; 7..16m blocks unless target is rapidly pulling away >= +2.5 m/s)
        is_close_blk = (0.5 <= d_rel <= 7.0) or (7.0 < d_rel <= 16.0 and v_rel < 2.5)
        # Pass-Through Launch detector: fast vehicle that just passed ego and is rapidly pulling away ahead (+3.5 m/s)
        is_fast_pullaway = bool(3.0 <= d_rel <= 32.0 and v_rel >= 3.5)
        # Carrot-aligned target-lane front TTC safety check (prevents diving into a slower target-lane vehicle)
        closing = max(0.0, -v_rel)
        is_ttc_bad = bool(
          d_rel <= 6.0
          or (d_rel < min_side_gap and v_rel < 1.0)
          or (
            closing > 0.5
            and (
              (d_rel < max(min_side_gap + 6.0, v_ego_ms * 1.25) and (d_rel / closing) < ttc_lim)
              or (d_rel + v_rel * 1.5 < min_side_gap)
            )
          )
        )
        if is_left:
          if is_close_blk:
            left_close = True
          if is_fast_pullaway:
            left_pass_through = True
          if is_ttc_bad:
            left_ttc_unsafe = True
          if 0.5 <= d_rel <= 85.0 and (left_closest_d <= 0.0 or d_rel < left_closest_d):
            left_closest_d = round(d_rel, 1)
            left_closest_v_kph = round(vk, 1)
        else:
          if is_close_blk:
            right_close = True
          if is_fast_pullaway:
            right_pass_through = True
          if is_ttc_bad:
            right_ttc_unsafe = True
          if 0.5 <= d_rel <= 85.0 and (right_closest_d <= 0.0 or d_rel < right_closest_d):
            right_closest_d = round(d_rel, 1)
            right_closest_v_kph = round(vk, 1)
        # Narrow target-lane front_slow tracking strictly to 1 adjacent lane (1.65..4.35m) so slow trucks
        # 1.5-2 lanes away (4.5..5.2m, e.g. 000000b2--30 0x3a8 at y=-5.1m) never trigger target-lane emergency braking!
        if streak >= 4 and 5.0 <= d_rel <= 85.0 and abs_y_lane <= 4.35:
          if is_left:
            if left_slow_d <= 0.0 or d_rel < left_slow_d:
              left_slow_d = round(d_rel, 1)
              left_slow_v_kph = round(vk, 1)
              left_slow_v_rel = round(v_rel, 2)
              left_slow_abs_y = round(abs_y_lane, 2)
          else:
            if right_slow_d <= 0.0 or d_rel < right_slow_d:
              right_slow_d = round(d_rel, 1)
              right_slow_v_kph = round(vk, 1)
              right_slow_v_rel = round(v_rel, 2)
              right_slow_abs_y = round(abs_y_lane, 2)

      # 3) 2-Lane-Over Mutual Merge Collision Predictor (5.2..8.5m lateral moving sharply inward >= 0.75 m/s)
      # Suppress when ego is actively yawing/steering (|yaw_rate| >= 1.8 dps or |steer| >= 3.5 deg) so ego's own
      # lane-change rotation never creates a geometric inward-velocity illusion on straight-moving cars 2 lanes over.
      ego_straight_for_mm = (abs(float(yaw_rate_dps)) < 1.8 and abs(float(steer_deg)) < 3.5)
      if ego_straight_for_mm and high_q and v_abs >= 5.0 and streak >= 6 and 5.0 <= d_rel <= 45.0 and 5.2 <= abs_y_lane <= 8.5:
        v_inward_m = -math.copysign(1.0, y_lane) * v_lat_lane if abs_y_lane > 1e-3 else 0.0
        if v_inward_m >= 0.75 and inward_travel >= 0.60:
          if y_lane > 0.0:
            left_mutual = True
            if left_mutual_d <= 0.0 or d_rel < left_mutual_d:
              left_mutual_d = round(d_rel, 1)
              left_mutual_vin = round(v_inward_m, 2)
          else:
            right_mutual = True
            if right_mutual_d <= 0.0 or d_rel < right_mutual_d:
              right_mutual_d = round(d_rel, 1)
              right_mutual_vin = round(v_inward_m, 2)

      # 4) Same-direction lateral traffic span for HybridLaneEstimator (strictly v_abs >= 3.5 m/s -> rejects oncoming/parked)
      if high_q and streak >= 5 and v_abs >= 3.5 and 3.0 <= d_rel <= 90.0 and 1.8 <= abs_y_lane <= 13.5:
        if y_lane > 0.0:
          if abs_y_lane > max_left_lat_m:
            max_left_lat_m = abs_y_lane
        else:
          if abs_y_lane > max_right_lat_m:
            max_right_lat_m = abs_y_lane

    def _analyze_side_lane(tracks: list[tuple[float, float, float, float]]) -> dict[str, Any]:
      if not tracks:
        return {
          "flow_kph": 0.0,
          "density": 0,
          "convoy_active": False,
          "convoy_count": 0,
          "min_abs_y_near": 0.0,
          "best_slot": {"available": True, "slot_start_m": 0.0, "slot_end_m": 95.0, "slot_mid_m": 47.5, "slot_len_m": 95.0, "slot_v_kph": 0.0},
        }
      s_tr = sorted(tracks, key=lambda item: item[0])
      # Deduplicate radar multi-returns within 4.5m longitudinal distance
      merged: list[tuple[float, float, float, float]] = []
      for item in s_tr:
        if not merged or (item[0] - merged[-1][0]) >= 4.5:
          merged.append(item)
      # Weighted flow speed & density within 0..85m
      w_sum = 0.0
      v_sum = 0.0
      dens = 0
      min_y_near = 0.0
      for d_i, vk_i, _vr_i, ay_i in merged:
        if d_i <= 85.0:
          w_i = 1.0 / (15.0 + d_i)
          w_sum += w_i
          v_sum += w_i * vk_i
          dens += 1
        if 0.5 <= d_i <= 22.0 and (min_y_near <= 0.0 or ay_i < min_y_near):
          min_y_near = ay_i
      flow_kph = round(v_sum / w_sum, 1) if w_sum > 0.0 else 0.0

      # Convoy detection: >=2 distinct vehicles within 5..95m spaced <= 55m moving slower than ego-4kph
      ego_kph = v_ego_ms * 3.6
      slow_cars = [item for item in merged if 5.0 <= item[0] <= 95.0 and (item[2] <= -1.0 or item[1] < max(55.0, ego_kph - 4.0))]
      convoy_cnt = 0
      convoy_act = False
      if len(slow_cars) >= 2:
        run_cnt = 1
        for i in range(1, len(slow_cars)):
          if (slow_cars[i][0] - slow_cars[i - 1][0]) <= 55.0:
            run_cnt += 1
            convoy_cnt = max(convoy_cnt, run_cnt)
            convoy_act = True
          else:
            run_cnt = 1

      # Best open slot detection (>= min_slot_len)
      min_slot_len = max(18.0, v_ego_ms * 0.85)
      best_slot = {"available": False, "slot_start_m": 0.0, "slot_end_m": 0.0, "slot_mid_m": 0.0, "slot_len_m": 0.0, "slot_v_kph": 0.0}
      prev_end = 0.0
      for d_i, vk_i, _vr_i, _ay_i in merged:
        gap_start = prev_end
        gap_end = max(prev_end, d_i - 2.5)
        gap_len = gap_end - gap_start
        if gap_len >= min_slot_len:
          best_slot = {
            "available": True,
            "slot_start_m": round(gap_start, 1),
            "slot_end_m": round(gap_end, 1),
            "slot_mid_m": round(0.5 * (gap_start + gap_end), 1),
            "slot_len_m": round(gap_len, 1),
            "slot_v_kph": round(vk_i, 1),
          }
          break
        prev_end = max(prev_end, d_i + 2.5)
      if not best_slot["available"] and (95.0 - prev_end) >= min_slot_len:
        gap_len = 95.0 - prev_end
        best_slot = {
          "available": True,
          "slot_start_m": round(prev_end, 1),
          "slot_end_m": 95.0,
          "slot_mid_m": round(0.5 * (prev_end + 95.0), 1),
          "slot_len_m": round(gap_len, 1),
          "slot_v_kph": 0.0,
        }
      return {
        "flow_kph": flow_kph,
        "density": dens,
        "convoy_active": convoy_act,
        "convoy_count": convoy_cnt,
        "min_abs_y_near": round(min_y_near, 2),
        "best_slot": best_slot,
      }

    left_meta = _analyze_side_lane(left_tracks)
    right_meta = _analyze_side_lane(right_tracks)

    if best_cutin is not None:
      self._cutin_latch_data = best_cutin
      self._cutin_latch_addr = best_cutin_addr
      self._cutin_latch_until = now + 0.30
    elif allow_cutin and self._cutin_latch_data is not None and now <= self._cutin_latch_until:
      # Release latch immediately if the latched track disappeared, passed ego (<2.5m), or drifted back outside our lane
      l_rec = self._tracks.get(self._cutin_latch_addr) if self._cutin_latch_addr is not None else None
      l_still_valid = False
      if l_rec is not None and float(l_rec[0]) >= 2.5:
        l_curv = curv if abs_curv <= 0.0045 else 0.0
        l_y_lane = float(l_rec[1]) - (0.5 * l_curv * float(l_rec[0]) * float(l_rec[0]))
        l_still_valid = abs(l_y_lane) <= 2.50
      if l_still_valid:
        best_cutin = dict(self._cutin_latch_data)
      else:
        self._cutin_latch_data = None
        self._cutin_latch_addr = None
        self._cutin_latch_until = 0.0
    else:
      self._cutin_latch_data = None
      self._cutin_latch_addr = None
      self._cutin_latch_until = 0.0

    cutin_out = best_cutin if best_cutin is not None else {
      "active": False, "alert": False, "stage": "", "side": "", "dist_m": 0.0,
      "v_rel_ms": 0.0, "v_abs_ms": 0.0, "v_kph": 0.0, "y_lat_m": 0.0, "v_inward_ms": 0.0, "ttc_s": 99.0, "source": "",
    }
    return {
      "available": available,
      "track_count": len(self._tracks),
      "max_left_lat_m": round(max_left_lat_m, 2),
      "max_right_lat_m": round(max_right_lat_m, 2),
      "cutin": cutin_out,
      "mutual_merge": {
        "left": left_mutual,
        "right": right_mutual,
        "left_dist_m": left_mutual_d,
        "right_dist_m": right_mutual_d,
        "left_v_inward": left_mutual_vin,
        "right_v_inward": right_mutual_vin,
      },
      "left_lane": {
        "close_blocking": left_close,
        "front_ttc_unsafe": left_ttc_unsafe,
        "front_closest_d_m": left_closest_d,
        "front_closest_v_kph": left_closest_v_kph,
        "front_slow_dist_m": left_slow_d,
        "front_slow_v_kph": left_slow_v_kph,
        "front_slow_v_rel_ms": left_slow_v_rel,
        "front_slow_abs_y_m": left_slow_abs_y,
        "mutual_merge": left_mutual,
        "pass_through_ready": bool(left_pass_through and not left_close and not left_mutual),
        **left_meta,
      },
      "right_lane": {
        "close_blocking": right_close,
        "front_ttc_unsafe": right_ttc_unsafe,
        "front_closest_d_m": right_closest_d,
        "front_closest_v_kph": right_closest_v_kph,
        "front_slow_dist_m": right_slow_d,
        "front_slow_v_kph": right_slow_v_kph,
        "front_slow_v_rel_ms": right_slow_v_rel,
        "front_slow_abs_y_m": right_slow_abs_y,
        "mutual_merge": right_mutual,
        "pass_through_ready": bool(right_pass_through and not right_close and not right_mutual),
        **right_meta,
      },
    }


class Ev4StockLaneGeomReceiver:
  """Passive CRC16-validated EV4 Bus 1 OEM lane geometry & road-edge receiver (0x360..0x364, 32B)."""

  def __init__(self) -> None:
    self._ego: tuple[float, dict[str, Any]] | None = None
    self._outer: tuple[float, dict[str, Any]] | None = None
    self._ranges: tuple[float, dict[str, Any]] | None = None
    self._edge_left: tuple[float, dict[str, Any]] | None = None
    self._edge_right: tuple[float, dict[str, Any]] | None = None

  @staticmethod
  def _valid_crc(addr: int, dat: bytes) -> bool:
    if len(dat) != 32:
      return False
    if _hkg_can_fd_checksum is None:
      return True
    return int.from_bytes(dat[:2], "little") == _hkg_can_fd_checksum(addr, None, dat)

  @staticmethod
  def _fresh(item: tuple[float, dict[str, Any]] | None, now: float) -> dict[str, Any] | None:
    if item is None:
      return None
    ts, val = item
    if ts > 0.0 and 0.0 <= (now - ts) <= STOCK_LANE_GEOM_MAX_AGE_S:
      return val
    return None

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    if src != 1 or addr not in EV4_STOCK_LANE_GEOM_ADDRS or not self._valid_crc(addr, dat):
      return False
    t = time.monotonic() if now is None else float(now)

    if addr == 0x360:
      left_off = int.from_bytes(dat[3:5], "little") & 0x1FFF
      right_off = int.from_bytes(dat[5:7], "little") & 0x1FFF
      left_hdg = int.from_bytes(dat[8:10], "little") & 0xFFF
      right_hdg = int.from_bytes(dat[12:14], "little") & 0xFFF
      left_curv = int.from_bytes(dat[16:20], "little") & 0x3FFFF
      right_curv = int.from_bytes(dat[20:24], "little") & 0x3FFFF
      left_ok = left_hdg != LANE_HEADING_UNAVAILABLE
      right_ok = right_hdg != LANE_HEADING_UNAVAILABLE
      if not (left_ok or right_ok):
        return False
      left_m = round(left_off * 0.01 - 30.0, 3) if left_ok else None
      right_m = round(right_off * 0.01 - 30.0, 3) if right_ok else None
      width_m = round(abs(left_m - right_m), 3) if (left_m is not None and right_m is not None) else None
      self._ego = (t, {
        "left_valid": left_ok,
        "left_offset_m": left_m,
        "left_heading_rad": round(left_hdg * 0.000977 - 2.0, 5) if left_ok else None,
        "left_curvature": round(left_curv * 0.000000977 - 0.125, 6) if left_ok else None,
        "right_valid": right_ok,
        "right_offset_m": right_m,
        "right_heading_rad": round(right_hdg * 0.000977 - 2.0, 5) if right_ok else None,
        "right_curvature": round(right_curv * 0.000000977 - 0.125, 6) if right_ok else None,
        "lane_width_m": width_m,
      })
      return True

    if addr == 0x361:
      l_hdg = int.from_bytes(dat[8:10], "little") & 0xFFF
      r_hdg = int.from_bytes(dat[12:14], "little") & 0xFFF
      l_ok = l_hdg != LANE_HEADING_UNAVAILABLE
      r_ok = r_hdg != LANE_HEADING_UNAVAILABLE
      if not (l_ok or r_ok):
        return False
      self._outer = (t, {
        "left_valid": l_ok,
        "left_offset_m": round((int.from_bytes(dat[3:5], "little") & 0x1FFF) * 0.01 - 30.0, 3) if l_ok else None,
        "right_valid": r_ok,
        "right_offset_m": round((int.from_bytes(dat[5:7], "little") & 0x1FFF) * 0.01 - 30.0, 3) if r_ok else None,
      })
      return True

    if addr == 0x362:
      l_end = round((int.from_bytes(dat[10:12], "little") & 0x7FF) * 0.1, 1)
      r_end = round((int.from_bytes(dat[12:14], "little") & 0x7FF) * 0.1, 1)
      l_start = round((int.from_bytes(dat[14:16], "little") & 0x7FF) * 0.1, 1)
      r_start = round((int.from_bytes(dat[16:18], "little") & 0x7FF) * 0.1, 1)
      l_ok = l_end > l_start
      r_ok = r_end > r_start
      if not (l_ok or r_ok):
        return False
      self._ranges = (t, {
        "left_valid": l_ok,
        "left_start_m": l_start if l_ok else None,
        "left_end_m": l_end if l_ok else None,
        "right_valid": r_ok,
        "right_start_m": r_start if r_ok else None,
        "right_end_m": r_end if r_ok else None,
      })
      return True

    if addr in (0x363, 0x364):
      side = dat[7] & 0xF
      hdg = int.from_bytes(dat[24:26], "little") & 0xFFF
      start_m = round(int.from_bytes(dat[10:12], "little") * 0.005, 2)
      end_m = round(int.from_bytes(dat[12:14], "little") * 0.005, 2)
      if hdg == LANE_HEADING_UNAVAILABLE or end_m <= start_m or side not in (1, 2):
        return False
      off_m = round((int.from_bytes(dat[28:30], "little") & 0x1FFF) * 0.01 - 30.0, 3)
      rec = {"valid": True, "offset_m": off_m, "start_m": start_m, "end_m": end_m}
      if side == 1:
        self._edge_left = (t, rec)
      else:
        self._edge_right = (t, rec)
      return True

    return False

  def to_dict(self, now: float | None = None) -> dict[str, Any]:
    t = time.monotonic() if now is None else float(now)
    ego = self._fresh(self._ego, t)
    outer = self._fresh(self._outer, t)
    ranges = self._fresh(self._ranges, t)
    edge_l = self._fresh(self._edge_left, t)
    edge_r = self._fresh(self._edge_right, t)
    return {
      "active": any(x is not None for x in (ego, outer, ranges, edge_l, edge_r)),
      "ego": ego,
      "outer": outer,
      "ranges": ranges,
      "left_road_edge": edge_l,
      "right_road_edge": edge_r,
    }


class Ev4AdasNaviManager:
  """Unified manager owning EV4 radar, ADASIS, SectionAverage, NaviTurn, TBT, lane-cam, TSR, GPS, and chassis decoders."""

  def __init__(self) -> None:
    self.rear_radar = Ev4RearRadarTracker()
    self.adasis = Ev4AdasisDecoder()
    self.section_avg = Ev4SectionAverage()
    self.navi_turn = Ev4NaviTurnDecoder()
    self.gps = Ev4VehicleGpsDecoder()
    self.tbt = Ev4TbtDecoder()
    self.lane_cam = Ev4LaneCamDecoder()
    self.stock_lane_geom = Ev4StockLaneGeomReceiver()
    self.tsr = Ev4TsrDecoder()
    self.chassis = Ev4ChassisMonitor()
    self.multi_radar = Ev4MultiRadarTracker()
    self._last_odo_mono: float = 0.0
    self._last_shm_write_mono: float = 0.0
    self._dirty: bool = False
    self._left_blinker: bool = False
    self._right_blinker: bool = False
    self._v_ego_ms: float = 0.0

  def _is_horizon_live(self, now: float) -> bool:
    fresh_364 = self.adasis.last_364_mono > 0.0 and (now - self.adasis.last_364_mono) <= 3.0
    fresh_363 = self.adasis.last_363_mono > 0.0 and (now - self.adasis.last_363_mono) <= 1.5
    return bool(fresh_364 and fresh_363 and self.adasis.pos_offset_m != 8191 and self.adasis.pos_range_avg_raw < 510)

  def _section_exits_early(self, now: float) -> bool:
    sec = self.adasis.section
    if sec is None or "end" not in sec:
      return False
    # Only explicit 0x2A3 TBT (never ADASIS horizon hints) can cancel an active section (carrot c3e50706f).
    if not self.tbt.is_explicit_fresh(now) or self.tbt._pending:
      return False
    if self.tbt.turn_info not in TBT_ROUTE_EXIT_TURN_INFOS or self.tbt.dist_m <= 0.0:
      return False
    turn_point = self.adasis.total_dist_m + self.tbt.dist_m
    return turn_point <= (float(sec["end"]) - EV4_SECTION_EARLY_EXIT_MARGIN_M)

  def _compute_section_state(self, now: float) -> dict[str, Any]:
    d = self.adasis.total_dist_m
    early_exit = self._section_exits_early(now)
    sec_speed = 0
    sec_dist = 0.0
    sec_key: Any = None
    fresh_363 = (self.adasis.last_363_mono > 0.0 and (now - self.adasis.last_363_mono) <= 1.5)
    fresh_364 = (self.adasis.last_364_mono > 0.0 and (now - self.adasis.last_364_mono) <= 3.0)
    raw_avg_363 = int(getattr(self.adasis, "pos_range_avg_raw", 511))
    car_avg_valid = fresh_363 and (1 <= raw_avg_363 <= ADASIS_RANGE_AVG_MAX_SPEED)
    if not early_exit:
      sec = self.adasis.section
      if sec is not None and (sec["start"] - 20.0) <= d <= sec["end"]:
        sec_speed = int(sec["speed"])
        sec_dist = round(max(0.0, sec["end"] - d), 1)
        sec_key = (int(round(sec["start"] / 50.0)), sec_speed)
      elif (self.tsr._ts_380 > 0.0 and (now - self.tsr._ts_380) <= 2.5
            and self.tsr.section_alert_380 and self.tsr.speed_limit_380 > 0):
        sec_speed = int(self.tsr.speed_limit_380)
        sec_key = ("380", sec_speed)
      elif car_avg_valid:
        # 0x363 POS_RANGE_AVG_SPEED is the vehicle's measured average speed (cluster basis, ~1.03x actual),
        # NOT the zone speed limit. Use fresh 0x364 SPEED_LIMIT (or fresh 0x363 map limit) as authoritative limit.
        lim_364 = int(self.adasis.speed_limit_kph) if (fresh_364 and 30 < int(self.adasis.speed_limit_kph) <= 200) else 0
        if lim_364 <= 0 and 30 < int(self.adasis.pos_map_speed_limit_kph) <= 200:
          lim_364 = int(self.adasis.pos_map_speed_limit_kph)
        if lim_364 > 0:
          sec_speed = lim_364
          sec_key = ("363", sec_speed)

    car_avg_valid_eff = car_avg_valid and not early_exit
    car_avg_kph = round(float(raw_avg_363) / 1.03, 1) if car_avg_valid_eff else 0.0
    # Export real 0x363 reading (None when stale or 510/511 unavailable) without synthesizing 0 on early_exit;
    # Ev4FusedSectionAverage handles car_early_exit explicitly without poisoning _car_out_ns or stripping app_in car avg.
    car_avg_raw_out = raw_avg_363 if (fresh_363 and raw_avg_363 < 510) else None
    self.section_avg.update(sec_speed > 0, float(sec_speed), now, d, section_key=sec_key)
    rem = sec_dist if sec_dist > 0.0 else None
    return {
      "section_active": bool(self.section_avg.active and not early_exit),
      "section_speed_kph": sec_speed if not early_exit else 0,
      "section_dist_m": sec_dist if not early_exit else 0.0,
      "section_bank_s": round(self.section_avg.bank_seconds(now, d), 2) if self.section_avg.active else 0.0,
      "section_allowance_kph": self.section_avg.allowance_kph(now, d, remaining_distance=rem) if (self.section_avg.active and not early_exit) else 0.0,
      "section_avg_kph": car_avg_kph if car_avg_kph > 0.0 else (self.section_avg.avg_speed_kph(now, d) if self.section_avg.active else 0.0),
      "car_section_avg_kph": car_avg_kph,
      "car_section_avg_raw": car_avg_raw_out,
      "section_early_exit": early_exit,
    }

  def update_vehicle_state(
    self,
    *,
    v_ego_ms: float,
    left_blinker: bool,
    right_blinker: bool,
    left_bsd_oem: bool,
    right_bsd_oem: bool,
    steer_deg: float = 0.0,
    gear_str: str = "",
    now: float | None = None,
  ) -> None:
    t = time.monotonic() if now is None else float(now)
    dt = (t - self._last_odo_mono) if self._last_odo_mono > 0.0 else 0.0
    self._last_odo_mono = t
    self._v_ego_ms = max(0.0, float(v_ego_ms))
    self._left_blinker = bool(left_blinker)
    self._right_blinker = bool(right_blinker)
    self.adasis.update_odometry(v_ego_ms, dt)
    self.tbt.update_odometry(self.adasis.total_dist_m, self._v_ego_ms)
    self.gps.update_odometry(self._v_ego_ms, t)
    self._compute_section_state(t)
    if v_ego_ms > 0.1 and (
      self.adasis.events
      or self.adasis.cam_status_speed > 0
      or self.adasis.section is not None
      or self.adasis.fork_pairs
      or self.navi_turn.points
      or self.tbt.is_explicit_fresh(t)
    ):
      self._dirty = True
    self.rear_radar.update_oem_bsd(left_bsd_oem, right_bsd_oem)
    self.chassis.update_context(steer_deg=steer_deg, icy_warn=self.tsr.icy_warn_1fa, gear_str=gear_str)

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    if src == 1 and ((0x3A5 <= addr <= 0x3C4) or (0x235 <= addr <= 0x248)):
      hit = self.multi_radar.feed_frame(src, addr, dat, now)
      if hit:
        self._dirty = True
      return hit
    t = time.monotonic() if now is None else float(now)
    hit = False
    if src == 1 and addr in EV4_STOCK_LANE_GEOM_ADDRS:
      hit = self.stock_lane_geom.feed_frame(src, addr, dat, t)
      if addr == 0x362:
        hit = self.lane_cam.feed_frame(src, addr, dat, t) or hit
      if hit:
        self._dirty = True
      return hit
    if addr == 0x161:
      hit = self.lane_cam.feed_frame(src, addr, dat, t)
    elif addr == 0x162:
      h1 = self.rear_radar.feed_frame(src, addr, dat, t)
      h2 = self.tsr.feed_frame(src, addr, dat, t)
      hit = h1 or h2
    elif addr == 0x1EA:
      h1 = self.rear_radar.feed_frame(src, addr, dat, t)
      h2 = self.lane_cam.feed_frame(src, addr, dat, t)
      hit = h1 or h2
    elif addr in (0x1BA, 0x1E5):
      hit = self.rear_radar.feed_frame(src, addr, dat, t)
    elif addr in (0x1B5, 0x362):
      hit = self.lane_cam.feed_frame(src, addr, dat, t)
    elif addr in (0x1FA, 0x380):
      hit = self.tsr.feed_frame(src, addr, dat, t)
    elif addr in (0x04A, 0x060, 0x0A0, 0x175, 0x2BA, 0x3D7):
      hit = self.chassis.feed_frame(src, addr, dat, t)
    elif addr == 0x206:
      hit = self.gps.feed_frame(src, addr, dat, t)
    elif addr == 0x2A3:
      hit = self.tbt.feed_frame(
        src, addr, dat, t,
        link_class=self.adasis.link_class,
        total_dist_m=self.adasis.total_dist_m,
        v_ego_ms=self._v_ego_ms,
      )
    elif addr in EV4_NAVI_BUS0_ADDRS:
      hit = self.adasis.feed_frame(src, addr, dat, t)
      if src == 0 and addr == 0x099:
        self.navi_turn.feed_segment_099(dat, t)
      elif src == 0 and addr == 0x09A:
        self.navi_turn.feed_stub_09a(
          dat, t, self.adasis.total_dist_m,
          live=self._is_horizon_live(t),
          tbt_present=self.tbt.is_explicit_fresh(t),
        )
    if hit:
      self._dirty = True
    return hit

  def to_dict(self, now: float | None = None) -> dict[str, Any]:
    t = time.monotonic() if now is None else float(now)
    tbt_d = self.tbt.to_dict(t)
    # When explicit 0x2A3 TBT is absent, promote confirmed selected-route ADASIS highway forks (0x099+0x09A 0xA9/0x49)
    # so vehicles without 0x2A3 on ECAN still get IC/JC fork TBT, 2500m fork-lane prep, ramp arming, and HUD guidance.
    if tbt_d["turn_source"] == 0 and not self.navi_turn.explicit_tbt_seen:
      hwy_fork = self.adasis.get_selected_highway_fork(t)
      if hwy_fork is not None:
        hf_ti, hf_dist = hwy_fork
        tbt_d["active"] = True
        tbt_d["fresh"] = True
        tbt_d["turn_source"] = 2
        tbt_d["turn_info"] = hf_ti
        tbt_d["direction"] = "fork_left" if hf_ti == 3 else "fork_right"
        tbt_d["label"] = "좌측 분기(경로)" if hf_ti == 3 else "우측 분기(경로)"
        tbt_d["dist_m"] = round(max(0.0, hf_dist), 1)
        tbt_d["mode"] = "adasis"
    fork_exit_armed = bool(
      tbt_d.get("active", False)
      and tbt_d.get("direction") in ("fork_left", "fork_right")
      and 0.0 < float(tbt_d.get("dist_m", 0.0) or 0.0) <= 450.0
    )
    adasis_d = self.adasis.to_dict(
      t,
      left_blinker=self._left_blinker,
      right_blinker=self._right_blinker,
      fork_exit_armed=fork_exit_armed,
    )
    sec_state = self._compute_section_state(t)
    adasis_d.update(sec_state)
    # EV4 native 2500 m fork target lane & close-range exit-opening veto (0x099 + 0x09A + 0x094)
    # Current lane / lane count come from 0x1EA byte 15 inside lane_cam (NOT rear_radar).
    rr_d = self.rear_radar.to_dict(t)
    lc_d = self.lane_cam.to_dict(t)
    fork_info = self.adasis.resolve_fork_lane(
      turn_info=int(tbt_d.get("turn_info", 0) or 0) if tbt_d.get("active", False) else 0,
      remaining_m=float(tbt_d.get("dist_m", 0.0) or 0.0) if tbt_d.get("active", False) else 0.0,
      cur_lane=int(lc_d.get("current_lane", 0) or 0),
      lane_cnt=int(lc_d.get("lane_count", 0) or 0),
      now=t,
    )
    adasis_d.update(fork_info)
    # Evaluate ADASIS selected-route city turns AFTER section/bump/camera policy (carrot c3e50706f)
    horizon_turn = self.navi_turn.evaluate(
      t, self.adasis.total_dist_m,
      live=self._is_horizon_live(t),
      link_class=int(adasis_d.get("link_class", 0)),
      tbt_present=(tbt_d["turn_source"] == 1),
    )
    if horizon_turn is not None:
      ht_side, ht_dist = horizon_turn
      ht_dir = "left" if ht_side == 1 else "right"
      ht_lbl = "좌회전(경로)" if ht_side == 1 else "우회전(경로)"
      adasis_d["horizon_turn"] = {
        "active": True,
        "side": ht_side,
        "turn_info": ht_side,
        "direction": ht_dir,
        "label": ht_lbl,
        "dist_m": round(ht_dist, 1),
      }
      if tbt_d["turn_source"] == 0:
        tbt_d["active"] = True
        tbt_d["fresh"] = True
        tbt_d["turn_source"] = 2
        tbt_d["turn_info"] = ht_side
        tbt_d["direction"] = ht_dir
        tbt_d["label"] = ht_lbl
        tbt_d["dist_m"] = round(max(0.0, ht_dist), 1)
        tbt_d["raw_dist_m"] = round(ht_dist, 1)
        tbt_d["in_intersection"] = bool(ht_dist <= 0.0)
        tbt_d["mode"] = "adasis"
    else:
      adasis_d["horizon_turn"] = {"active": False, "side": 0, "turn_info": 0, "direction": "none", "label": "", "dist_m": 0.0}

    on_ctrl = self.adasis._on_controlled_access()
    tsr_d = self.tsr.to_dict(t, on_controlled_access=on_ctrl)
    adasis_d["school_zone_380"] = bool(tsr_d.get("school_zone_380", False))

    chassis_d = self.chassis.to_dict(t)
    yaw_dps = float(chassis_d.get("yaw_rate_dps", 0.0))
    multi_radar_d = self.multi_radar.evaluate(
      t,
      v_ego_ms=self._v_ego_ms,
      steer_deg=self.chassis._steer_deg,
      yaw_rate_dps=yaw_dps,
      left_blinker=self._left_blinker,
      right_blinker=self._right_blinker,
    )
    # Fuse 0x1EA front-corner bumper radar (1.0..6.2m) when Bus 1 multi-radar misses or sees a farther track
    curv_est = (math.radians(yaw_dps) / max(self._v_ego_ms, 5.0)) if self._v_ego_ms >= 5.0 else 0.0
    fc_ci = self.rear_radar.evaluate_front_corner_cutin(
      t,
      v_ego_ms=self._v_ego_ms,
      steer_deg=self.chassis._steer_deg,
      curv=curv_est,
      left_blinker=self._left_blinker,
      right_blinker=self._right_blinker,
    )
    if fc_ci is not None:
      mr_ci = multi_radar_d.get("cutin")
      if (not isinstance(mr_ci, dict)) or (not mr_ci.get("active")) or (float(fc_ci["dist_m"]) + 2.0 < float(mr_ci.get("dist_m", 99.0) or 99.0)):
        multi_radar_d["cutin"] = fc_ci
    return {
      "updated_wall": time.time(),
      "rear_radar": rr_d,
      "multi_radar": multi_radar_d,
      "adasis": adasis_d,
      "tbt": tbt_d,
      "lane_cam": lc_d,
      "stock_lane_geom": self.stock_lane_geom.to_dict(t),
      "tsr": tsr_d,
      "gps": self.gps.to_dict(t),
      "chassis": chassis_d,
    }

  def maybe_write_shm(
    self,
    now: float | None = None,
    min_interval: float = 0.25,
    path: str = EV4_ADAS_NAVI_SHM_PATH,
  ) -> bool:
    if not self._dirty:
      return False
    t = time.monotonic() if now is None else float(now)
    fc_active = self.rear_radar._fc_cutin_latch_data is not None and t <= self.rear_radar._fc_cutin_latch_until
    eff_interval = min(min_interval, 0.05) if (self.multi_radar.has_cutin_activity(t) or fc_active) else min_interval
    if (t - self._last_shm_write_mono) < eff_interval:
      return False
    parent = os.path.dirname(path)
    if not parent or not os.path.isdir(parent):
      return False
    payload = self.to_dict(t)
    tmp_path = f"{path}.tmp.{os.getpid()}"
    try:
      with open(tmp_path, "w", encoding="utf-8") as f:
        f.write(json.dumps(payload, separators=(",", ":")))
      os.replace(tmp_path, path)
      global _SHM_CACHE_PATH, _SHM_CACHE_MTIME, _SHM_CACHE_DATA
      try:
        _SHM_CACHE_PATH = path
        _SHM_CACHE_MTIME = os.stat(path).st_mtime
        _SHM_CACHE_DATA = payload
      except OSError:
        pass
      self._last_shm_write_mono = t
      self._dirty = False
      return True
    except Exception:
      try:
        if os.path.exists(tmp_path):
          os.unlink(tmp_path)
      except Exception:
        pass
      return False


def read_ev4_adas_navi_shm(
  path: str = EV4_ADAS_NAVI_SHM_PATH,
  max_age_s: float = 5.0,
) -> dict[str, Any] | None:
  global _SHM_CACHE_PATH, _SHM_CACHE_MTIME, _SHM_CACHE_DATA
  try:
    st = os.stat(path)
  except OSError:
    return None
  if max_age_s > 0.0 and (time.time() - st.st_mtime) > max_age_s:
    return None
  if _SHM_CACHE_PATH == path and _SHM_CACHE_MTIME == st.st_mtime and _SHM_CACHE_DATA is not None:
    return _SHM_CACHE_DATA
  try:
    with open(path, "r", encoding="utf-8") as f:
      data = json.load(f)
    if isinstance(data, dict):
      _SHM_CACHE_PATH = path
      _SHM_CACHE_MTIME = st.st_mtime
      _SHM_CACHE_DATA = data
      return data
  except Exception:
    return None
  return None
