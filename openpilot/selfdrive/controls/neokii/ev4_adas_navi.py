from __future__ import annotations

import json
import math
import os
import time
from typing import Any

EV4_NAVI_BUS0_ADDRS = (0x093, 0x094, 0x098, 0x099, 0x09A, 0x2A3, 0x364)
EV4_RADAR_BUS2_ADDRS = (0x1EA, 0x162, 0x1BA, 0x1E5)
EV4_ADAS_NAVI_SHM_PATH = "/dev/shm/ev4_adas_navi.json"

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
ADASIS_ROUTE_TIMEOUT_S = 2.5
ADASIS_BUMP_RECONFIRM_DELTA_M = 15.0
ADASIS_BUMP_MAX_ROAD_LIMIT_KPH = 60   # >= 60 km/h arterial roads must not accept phantom 30 km/h bumps
ADASIS_SECTION_DIST_SCALE = 20.0

# Verified EV4 0x2A3 TBT display codes (Stock Navi + CarPlay)
TBT_CODE_MAP: dict[int, tuple[str, str, int]] = {
  0x46: ("좌회전", "left", 1),
  0x47: ("좌측 방향", "fork_left", 3),
  0x43: ("우회전", "right", 2),
  0x48: ("유턴", "uturn", 1),
  0x41: ("좌측 분기", "fork_left", 3),
  0x42: ("우측 분기", "fork_right", 4),
  0xA1: ("우측 진입", "fork_right", 4),
  0xA4: ("우측 출구", "fork_right", 4),
  0x11: ("우측 출구", "fork_right", 4),
  0x93: ("우측 진출", "fork_right", 4),      # CarPlay exit / IC loop
  0x95: ("곡선 램프", "fork_right", 4),      # CarPlay entry / curve ramp
  0xB2: ("톨게이트", "toll", 5),
  0x30: ("톨게이트", "toll", 5),
  0x54: ("직진(고가)", "straight", 5),
  0x58: ("직진(지하)", "straight", 5),
  0x5B: ("직진(옆길)", "straight", 5),
  0x2E: ("직진(고가)", "straight", 5),
  0x2C: ("직진(옆길)", "straight", 5),
  0x73: ("경유지 접근", "straight", 5),
  0x77: ("경유지 접근", "straight", 5),
  0x72: ("목적지 접근", "dest", 7),
  0x03: ("목적지 도착", "dest", 8),
  0x08: ("안내 종료", "none", 0),
  0x02: ("경로 이탈", "reroute", 0),
  0x09: ("경로 재탐색", "reroute", 0),
}

_SHM_CACHE_MTIME: float | None = None
_SHM_CACHE_DATA: dict[str, Any] | None = None


def _is_ff_padding(chunk: bytes) -> bool:
  return all(b == 0xFF for b in chunk)


class _SideRearState:
  """Tracks one rear corner radar side (left or right) to distinguish approaching vs receding saturation."""

  def __init__(self) -> None:
    self.dist_m: float = 0.0
    self.oem_bsd: bool = False
    self.front_bsd: bool = False
    self.far_approach: bool = False
    self.receding: bool = False
    self.prev_dist_m: float = 0.0
    self.sat_start_mono: float = 0.0
    self.last_far_mono: float = 0.0
    self.last_rx_mono: float = 0.0

  def update(self, dist_m: float, now: float) -> None:
    d = round(max(0.0, float(dist_m)), 1)
    prev = self.prev_dist_m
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
    elif d > 0.05:
      # Measured 0.1 .. 24.8 m range
      self.far_approach = False
      self.receding = False
      self.sat_start_mono = 0.0
    else:
      # Clear (0.0 m) - keep brief hold on far_approach against 1-2 dropped frames
      self.receding = False
      self.sat_start_mono = 0.0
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
      "oem_bsd": bool(self.oem_bsd or self.front_bsd),
    }


class Ev4RearRadarTracker:
  """Combines 0x1EA, 0x162, 0x1BA, and 0x1E5 for EV4 long-range (25~88m) rear approach detection."""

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
    now: float | None = None,
  ) -> None:
    t = time.monotonic() if now is None else float(now)
    if lr_1ea is not None and rr_1ea is not None:
      self._lr_1ea = max(0.0, float(lr_1ea))
      self._rr_1ea = max(0.0, float(rr_1ea))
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
    return {
      "left": self.left.to_dict(now),
      "right": self.right.to_dict(now),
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

    # 0x099 SEGMENT
    self.route_state: int = 0
    self.path_index: int | None = None
    self.road_class: int = 0

    # Active queues (distance anchored to self.total_dist_m)
    self.events: list[dict[str, Any]] = []        # camera / bump / school_zone from 0x093
    self.curves: list[dict[str, Any]] = []        # main curves from 0x094
    self.ramp_curves: list[dict[str, Any]] = []   # ramp curves from 0x098
    self.section: dict[str, Any] | None = None    # EV4 section camera from 0x094
    self.stub_exit_dist_m: float | None = None
    self.stub_exit_side: int = 0                  # 1=left, 2=right
    self.stub_target_dist_m: float | None = None
    self.last_093_debug: dict[str, Any] | None = None

    self.rx_counts: dict[str, int] = {
      "0x093": 0, "0x094": 0, "0x098": 0, "0x099": 0, "0x09a": 0, "0x364": 0,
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

    if addr == 0x364 and n >= 16:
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
        return False
      raw = int.from_bytes(chunk, "little")
      pidx = (raw >> 13) & 0x3F
      rstate = (raw >> 22) & 0x3
      rclass = (raw >> 24) & 0x7
      if pidx in (0, 63) and rstate in (0, 1):
        rstate = 3
      if rclass != 7:
        self.road_class = rclass
      if rstate in (2, 3):
        self.curves.clear()
        self.ramp_curves.clear()
        self.events.clear()
        self.section = None
        self.cam_status_event = None
        self.path_index = None
      else:
        path_changed = self.path_index is not None and self.path_index != pidx
        left_route = self.route_state == 1 and rstate != 1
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
      if _is_ff_padding(chunk):
        return False
      val = int.from_bytes(chunk, "little")
      offset = val & 0x1FFF
      self.rx_counts["0x09a"] += 1
      self.last_rx_mono = t
      if 0 < offset <= ADASIS_MAX_EVENT_DIST_M:
        self.stub_target_dist_m = self.total_dist_m + float(offset)
      return True

    return False

  def compute_curve_preview(
    self,
    *,
    left_blinker: bool = False,
    right_blinker: bool = False,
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
    ramp_armed = (self.frw_info in ADASIS_RAMP_FRWINFO_VALUES) and (left_blinker != right_blinker)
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

  def to_dict(self, now: float, *, left_blinker: bool = False, right_blinker: bool = False) -> dict[str, Any]:
    if self.route_state == 1 and self.last_099_mono > 0.0 and (now - self.last_099_mono) > ADASIS_ROUTE_TIMEOUT_S:
      self.route_state = 0
    self._prune()
    fresh_364 = self.last_364_mono > 0.0 and (now - self.last_364_mono) <= 3.0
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
      cam_speed == 0 and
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
      left_blinker=left_blinker, right_blinker=right_blinker, now=now,
    )
    return {
      "available": fresh_364 or (self.last_rx_mono > 0.0 and (now - self.last_rx_mono) <= 5.0),
      "speed_limit_kph": self.speed_limit_kph if fresh_364 else 0,
      "link_class": self.link_class if fresh_364 else 0,
      "frw_info": self.frw_info if fresh_364 else 0,
      "toll_exist": self.toll_exist if fresh_364 else 0,
      "tunnel_exist": self.tunnel_exist if fresh_364 else 0,
      "country_code": self.country_code if fresh_364 else 0,
      "map_source": self.map_source if fresh_364 else 0,
      "route_state": self.route_state,
      "road_class": self.road_class,
      "path_index": self.path_index,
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


class Ev4TbtDecoder:
  """Pure-Python decoder for Kia EV4 0x2A3 Stock Navi & CarPlay Turn-by-Turn frames."""

  def __init__(self) -> None:
    self.rx_count: int = 0
    self.last_rx_mono: float = 0.0
    self.last_code: int = 0
    self.label: str = ""
    self.direction: str = "none"
    self.turn_info: int = 0
    self.mode: str = ""  # "stock" or "carplay"
    self.last_hex: str = ""

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    if addr != 0x2A3 or src not in (0, 2) or len(dat) < 16:
      return False
    t = time.monotonic() if now is None else float(now)
    b8 = dat[8]
    b9 = dat[9]
    b11 = dat[11]
    b15_lo = dat[15] & 0x0F

    if b8 in (0x93, 0x95):
      self.mode = "carplay"
    elif not self.mode and b8 in (0x0D, 0x11, 0x30, 0xA1, 0xA4, 0xB2):
      self.mode = "stock"

    if b8 == 0x0D:
      if b9 == 0x03 and b11 == 0x00 and b15_lo == 0:
        lbl, direction, ti = ("좌측 분기", "fork_left", 3)
      elif b9 == 0x03 and b11 == 0x03 and b15_lo == 1:
        lbl, direction, ti = ("우측 진입", "fork_right", 4)
      elif b9 == 0x03 and b11 == 0x03 and b15_lo == 3:
        lbl, direction, ti = ("JC 우측 분기", "fork_right", 4)
      else:
        lbl, direction, ti = ("우측 분기/루프", "fork_right", 4)
    elif b8 in TBT_CODE_MAP:
      lbl, direction, ti = TBT_CODE_MAP[b8]
    else:
      lbl, direction, ti = (f"안내(0x{b8:02X})", "none", 0)

    self.rx_count += 1
    self.last_rx_mono = t
    self.last_code = b8
    self.label = lbl
    self.direction = direction
    self.turn_info = ti
    self.last_hex = dat[:16].hex()
    return True

  def to_dict(self, now: float) -> dict[str, Any]:
    fresh = self.last_rx_mono > 0.0 and (now - self.last_rx_mono) <= 4.0
    active = fresh and self.turn_info > 0 and self.direction not in ("none", "reroute")
    return {
      "received": self.rx_count > 0,
      "fresh": fresh,
      "active": active,
      "rx_count": self.rx_count,
      "code": f"0x{self.last_code:02X}" if self.rx_count > 0 else "",
      "label": self.label if fresh else "",
      "direction": self.direction if fresh else "none",
      "turn_info": self.turn_info if fresh else 0,
      "mode": self.mode or ("stock" if self.rx_count > 0 else ""),
      "last_hex": self.last_hex,
    }


class Ev4AdasNaviManager:
  """Unified manager owning rear radar, ADASIS, and 0x2A3 TBT decoders + atomic /dev/shm IPC."""

  def __init__(self) -> None:
    self.rear_radar = Ev4RearRadarTracker()
    self.adasis = Ev4AdasisDecoder()
    self.tbt = Ev4TbtDecoder()
    self._last_odo_mono: float = 0.0
    self._last_shm_write_mono: float = 0.0
    self._dirty: bool = False
    self._left_blinker: bool = False
    self._right_blinker: bool = False

  def update_vehicle_state(
    self,
    *,
    v_ego_ms: float,
    left_blinker: bool,
    right_blinker: bool,
    left_bsd_oem: bool,
    right_bsd_oem: bool,
    now: float | None = None,
  ) -> None:
    t = time.monotonic() if now is None else float(now)
    dt = (t - self._last_odo_mono) if self._last_odo_mono > 0.0 else 0.0
    self._last_odo_mono = t
    self._left_blinker = bool(left_blinker)
    self._right_blinker = bool(right_blinker)
    self.adasis.update_odometry(v_ego_ms, dt)
    if v_ego_ms > 0.1 and (self.adasis.events or self.adasis.cam_status_speed > 0 or self.adasis.section is not None):
      self._dirty = True
    self.rear_radar.update_oem_bsd(left_bsd_oem, right_bsd_oem)

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    t = time.monotonic() if now is None else float(now)
    hit = False
    if addr in EV4_RADAR_BUS2_ADDRS:
      hit = self.rear_radar.feed_frame(src, addr, dat, t)
    elif addr == 0x2A3:
      hit = self.tbt.feed_frame(src, addr, dat, t)
    elif addr in EV4_NAVI_BUS0_ADDRS:
      hit = self.adasis.feed_frame(src, addr, dat, t)
    if hit:
      self._dirty = True
    return hit

  def to_dict(self, now: float | None = None) -> dict[str, Any]:
    t = time.monotonic() if now is None else float(now)
    return {
      "updated_wall": time.time(),
      "rear_radar": self.rear_radar.to_dict(t),
      "adasis": self.adasis.to_dict(t, left_blinker=self._left_blinker, right_blinker=self._right_blinker),
      "tbt": self.tbt.to_dict(t),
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
    if (t - self._last_shm_write_mono) < min_interval:
      return False
    parent = os.path.dirname(path)
    if not parent or not os.path.isdir(parent):
      return False
    payload = self.to_dict(t)
    tmp_path = f"{path}.tmp.{os.getpid()}"
    try:
      with open(tmp_path, "w", encoding="utf-8") as f:
        json.dump(payload, f, separators=(",", ":"))
      os.replace(tmp_path, path)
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
  global _SHM_CACHE_MTIME, _SHM_CACHE_DATA
  try:
    st = os.stat(path)
  except OSError:
    return None
  if max_age_s > 0.0 and (time.time() - st.st_mtime) > max_age_s:
    return None
  if _SHM_CACHE_MTIME == st.st_mtime and _SHM_CACHE_DATA is not None:
    return _SHM_CACHE_DATA
  try:
    with open(path, "r", encoding="utf-8") as f:
      data = json.load(f)
    if isinstance(data, dict):
      _SHM_CACHE_MTIME = st.st_mtime
      _SHM_CACHE_DATA = data
      return data
  except Exception:
    return None
  return None
