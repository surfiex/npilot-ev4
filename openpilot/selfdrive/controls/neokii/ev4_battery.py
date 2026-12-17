from __future__ import annotations

from collections import deque
import json
import os
import struct
import time
from typing import Any

EV4_BATT_CAN_ADDRS = (0x055, 0x120, 0x150, 0x215, 0x21A, 0x225, 0x235, 0x255, 0x2B5, 0x2FA, 0x320)
EV4_BATT_SHM_PATH = "/dev/shm/ev4_battery.json"
EV4_USABLE_KWH = 81.4
EV4_CELL_COUNT = 93

_SHM_CACHE_MTIME: float | None = None
_SHM_CACHE_DATA: dict[str, Any] | None = None


def _valid_temp(val: int) -> bool:
  return -40 <= val <= 85


def _valid_cell_mv(mv: int) -> bool:
  return 2000 <= mv <= 4600


class Ev4BatteryDecoder:
  """Pure-Python decoder for verified Kia EV4 Bus 0 CAN-FD BMS frames."""

  def __init__(self) -> None:
    self.soc_pct: float | None = None
    self.soc_source: str | None = None
    self.bms_soc_pct: float | None = None
    self.start_soc_pct: float | None = None
    self.pack_v: float | None = None
    self.current_a: float | None = None
    self.power_kw: float | None = None
    self.motor_rpm: int | None = None
    self.peak_motor_rpm: int = 0
    self._motor_rpm_mono: float = 0.0
    self.dte_km: int | None = None
    self.temp_min_c: float | None = None
    self.temp_max_c: float | None = None
    self.temp_c: float | None = None
    self.module_temps_c: list[int] = []
    self.cell_max_mv: int = 0
    self.cell_min_mv: int = 0
    self.cells_mv: list[int] = [0] * EV4_CELL_COUNT
    self.aux_12v: float | None = None
    self.odo_km: float | None = None
    self.peak_discharge_kw: float | None = None
    self.peak_regen_kw: float | None = None
    self.kwh_discharged: float = 0.0
    self.kwh_regen: float = 0.0
    self.kw_history: deque[tuple[float, float]] = deque(maxlen=90)

    self.last_rx_mono: float = 0.0
    self.last_rx_wall: float = 0.0
    self._last_power_mono: float = 0.0
    self._last_history_mono: float = 0.0
    self._last_shm_write_mono: float = 0.0
    self._dirty: bool = False

  def _update_soc(self, raw_half_pct: int, source: str) -> bool:
    # Ignore 0x00 (0.0%) boot-init frames emitted briefly at EV4 IG-ON before BMS initializes
    if not (0 < raw_half_pct <= 200):
      return False
    soc = round(raw_half_pct * 0.5, 1)
    # 0x2FA[15] is primary; only fall back to 0x21A / 0x320 when primary hasn't been seen
    if source != "0x2fa" and self.soc_source == "0x2fa":
      return False
    self.soc_pct = soc
    self.soc_source = source
    if self.start_soc_pct is None:
      self.start_soc_pct = soc
    return True

  def _update_power(self, now: float) -> None:
    if self.pack_v is None or self.current_a is None:
      return
    kw = round((self.pack_v * self.current_a) / 1000.0, 2)
    if self._last_power_mono > 0.0:
      dt = now - self._last_power_mono
      if 0.0 < dt <= 2.0:
        avg_kw = (self.power_kw + kw) * 0.5 if self.power_kw is not None else kw
        dkwh = abs(avg_kw) * (dt / 3600.0)
        if avg_kw >= 0.0:
          self.kwh_discharged += dkwh
        else:
          self.kwh_regen += dkwh
    self._last_power_mono = now
    self.power_kw = kw

    if kw >= 0.0:
      if self.peak_discharge_kw is None or kw > self.peak_discharge_kw:
        self.peak_discharge_kw = kw
    else:
      regen_mag = round(-kw, 2)
      if self.peak_regen_kw is None or regen_mag > self.peak_regen_kw:
        self.peak_regen_kw = regen_mag

    if now - self._last_history_mono >= 0.35:
      self.kw_history.append((round(now, 2), kw))
      self._last_history_mono = now

  def _refresh_temp_summary(self) -> None:
    if self.temp_min_c is not None and self.temp_max_c is not None:
      self.temp_c = round((self.temp_min_c + self.temp_max_c) * 0.5, 1)
    elif self.temp_max_c is not None:
      self.temp_c = float(self.temp_max_c)
    elif self.temp_min_c is not None:
      self.temp_c = float(self.temp_min_c)
    elif self.module_temps_c:
      self.temp_c = round(sum(self.module_temps_c) / len(self.module_temps_c), 1)

  @property
  def cell_diff_mv(self) -> int:
    if self.cell_max_mv > 0 and self.cell_min_mv > 0 and self.cell_max_mv >= self.cell_min_mv:
      return self.cell_max_mv - self.cell_min_mv
    valid = [mv for mv in self.cells_mv if mv > 0]
    if len(valid) >= 2:
      return max(valid) - min(valid)
    return 0

  @property
  def effective_cell_max_mv(self) -> int:
    if self.cell_max_mv > 0:
      return self.cell_max_mv
    valid = [mv for mv in self.cells_mv if mv > 0]
    return max(valid) if valid else 0

  @property
  def effective_cell_min_mv(self) -> int:
    if self.cell_min_mv > 0:
      return self.cell_min_mv
    valid = [mv for mv in self.cells_mv if mv > 0]
    return min(valid) if valid else 0

  @property
  def est_eff_km_per_kwh(self) -> float | None:
    if self.dte_km is None or self.dte_km <= 0 or self.soc_pct is None or self.soc_pct <= 1.0:
      return None
    rem_kwh = EV4_USABLE_KWH * (self.soc_pct / 100.0)
    if rem_kwh <= 0.1:
      return None
    return round(self.dte_km / rem_kwh, 2)

  def feed_frame(self, src: int, addr: int, dat: bytes, now: float | None = None) -> bool:
    if src != 0 or addr not in EV4_BATT_CAN_ADDRS:
      return False
    now_mono = time.monotonic() if now is None else float(now)
    now_wall = time.time()
    updated = False

    if addr == 0x2FA and len(dat) >= 16:
      if self._update_soc(dat[15], "0x2fa"):
        updated = True
      curr_raw = struct.unpack_from("<h", dat, 8)[0]
      if -3000 <= curr_raw <= 5000:
        self.current_a = round(curr_raw * 0.1, 1)
        self._update_power(now_mono)
        updated = True
      t_min = struct.unpack_from("<b", dat, 10)[0]
      t_max = struct.unpack_from("<b", dat, 11)[0]
      if _valid_temp(t_min) and _valid_temp(t_max) and t_min <= t_max + 5:
        self.temp_min_c = float(t_min)
        self.temp_max_c = float(t_max)
        self._refresh_temp_summary()
        updated = True

    elif addr == 0x235 and len(dat) >= 15:
      raw_bms = dat[10]
      if 0 < raw_bms <= 200:
        self.bms_soc_pct = round(raw_bms * 0.5, 1)
        updated = True
      raw_v = struct.unpack_from("<H", dat, 13)[0]
      pack_v = round(raw_v * 0.1, 1)
      if 200.0 <= pack_v <= 900.0:
        self.pack_v = pack_v
        self._update_power(now_mono)
        updated = True

    elif addr == 0x2B5 and len(dat) >= 10:
      raw_dte = struct.unpack_from("<H", dat, 8)[0]
      if 0 <= raw_dte <= 1500:
        self.dte_km = raw_dte
        updated = True

    elif addr == 0x055 and len(dat) >= 12:
      c_max = struct.unpack_from("<H", dat, 8)[0]
      c_min = struct.unpack_from("<H", dat, 10)[0]
      if _valid_cell_mv(c_max) and _valid_cell_mv(c_min) and c_max >= c_min:
        self.cell_max_mv = c_max
        self.cell_min_mv = c_min
        updated = True

    elif addr == 0x120 and len(dat) >= 5:
      # Verified Kia EV4 Bus 0 0x120 (32B, 50Hz, CRC-16 ^ 0x9F5B): front drive motor RPM (91.24 RPM per km/h)
      raw_rpm = struct.unpack_from("<h", dat, 3)[0]
      if -5000 <= raw_rpm <= 20000:
        self.motor_rpm = int(raw_rpm)
        self._motor_rpm_mono = now_mono
        if abs(raw_rpm) > self.peak_motor_rpm:
          self.peak_motor_rpm = abs(int(raw_rpm))
        updated = True

    elif addr == 0x150 and len(dat) >= 11:
      mods = list(struct.unpack_from("<4b", dat, 7))
      if all(_valid_temp(t) for t in mods):
        self.module_temps_c = mods
        if self.temp_min_c is None:
          self.temp_min_c = float(min(mods))
        if self.temp_max_c is None:
          self.temp_max_c = float(max(mods))
        self._refresh_temp_summary()
        updated = True

    elif addr == 0x215 and len(dat) >= 31 and dat[3] == 0x01:
      start_cell = dat[4]
      if 1 <= start_cell <= EV4_CELL_COUNT and (start_cell - 1) % 13 == 0:
        for idx in range(13):
          cell_idx = start_cell - 1 + idx
          if cell_idx >= EV4_CELL_COUNT:
            break
          mv = struct.unpack_from("<H", dat, 5 + idx * 2)[0]
          if _valid_cell_mv(mv):
            self.cells_mv[cell_idx] = mv
            updated = True

    elif addr == 0x21A and len(dat) >= 9:
      if dat[4] == 0x03 and self._update_soc(dat[7], "0x21a"):
        updated = True
      if len(dat) >= 31 and dat[24] == 0x01:
        for idx in range(3):
          if self.cells_mv[idx] == 0:
            mv = struct.unpack_from("<H", dat, 25 + idx * 2)[0]
            if _valid_cell_mv(mv):
              self.cells_mv[idx] = mv
              updated = True

    elif addr == 0x320 and len(dat) >= 8:
      if self._update_soc(dat[7], "0x320"):
        updated = True

    if updated:
      self.last_rx_mono = now_mono
      self.last_rx_wall = now_wall
      self._dirty = True
    return updated

  def set_aux_12v(self, val: float | None) -> None:
    if val is not None and 5.0 <= val <= 18.0:
      self.aux_12v = round(float(val), 2)

  def set_odo_km(self, val: float | None) -> None:
    if val is not None and val >= 0.0:
      self.odo_km = round(float(val), 1)

  def to_dict(self, now: float | None = None) -> dict[str, Any]:
    now_mono = time.monotonic() if now is None else float(now)
    c_max = self.effective_cell_max_mv
    c_min = self.effective_cell_min_mv
    age_s = round(max(0.0, now_mono - self.last_rx_mono), 2) if self.last_rx_mono > 0.0 else None
    cells_populated = sum(1 for mv in self.cells_mv if mv > 0)
    return {
      "available": self.last_rx_mono > 0.0,
      "age_s": age_s,
      "updated_wall": self.last_rx_wall,
      "usable_kwh": EV4_USABLE_KWH,
      "soc_pct": self.soc_pct,
      "bms_soc_pct": self.bms_soc_pct,
      "start_soc_pct": self.start_soc_pct,
      "pack_v": self.pack_v,
      "current_a": self.current_a,
      "power_kw": self.power_kw,
      "motor_rpm": self.motor_rpm,
      "peak_motor_rpm": self.peak_motor_rpm,
      "dte_km": self.dte_km,
      "est_eff_km_per_kwh": self.est_eff_km_per_kwh,
      "temp_min_c": self.temp_min_c,
      "temp_max_c": self.temp_max_c,
      "temp_c": self.temp_c,
      "module_temps_c": list(self.module_temps_c),
      "cell_max_mv": c_max,
      "cell_min_mv": c_min,
      "cell_diff_mv": self.cell_diff_mv,
      "cell_count": EV4_CELL_COUNT,
      "cells_populated": cells_populated,
      "cells_mv": list(self.cells_mv),
      "aux_12v": self.aux_12v,
      "odo_km": self.odo_km,
      "peak_discharge_kw": self.peak_discharge_kw,
      "peak_regen_kw": self.peak_regen_kw,
      "kwh_discharged": round(self.kwh_discharged, 4),
      "kwh_regen": round(self.kwh_regen, 4),
      "kw_history": [kw for _, kw in self.kw_history],
    }

  def sync_from_dict(self, data: dict[str, Any]) -> bool:
    if not isinstance(data, dict) or not data.get("available"):
      return False
    if data.get("soc_pct") is not None:
      self.soc_pct = float(data["soc_pct"])
      if self.start_soc_pct is None:
        self.start_soc_pct = float(data.get("start_soc_pct") or self.soc_pct)
    if data.get("bms_soc_pct") is not None:
      self.bms_soc_pct = float(data["bms_soc_pct"])
    if data.get("pack_v") is not None:
      self.pack_v = float(data["pack_v"])
    if data.get("current_a") is not None:
      self.current_a = float(data["current_a"])
    if data.get("power_kw") is not None:
      self.power_kw = float(data["power_kw"])
    if data.get("motor_rpm") is not None:
      self.motor_rpm = int(data["motor_rpm"])
    if data.get("peak_motor_rpm") is not None:
      self.peak_motor_rpm = max(self.peak_motor_rpm, int(data["peak_motor_rpm"]))
    if data.get("dte_km") is not None:
      self.dte_km = int(data["dte_km"])
    if data.get("temp_min_c") is not None:
      self.temp_min_c = float(data["temp_min_c"])
    if data.get("temp_max_c") is not None:
      self.temp_max_c = float(data["temp_max_c"])
    if data.get("temp_c") is not None:
      self.temp_c = float(data["temp_c"])
    mods = data.get("module_temps_c")
    if isinstance(mods, list) and mods:
      self.module_temps_c = [int(t) for t in mods]
    if data.get("cell_max_mv"):
      self.cell_max_mv = int(data["cell_max_mv"])
    if data.get("cell_min_mv"):
      self.cell_min_mv = int(data["cell_min_mv"])
    cells = data.get("cells_mv")
    if isinstance(cells, list) and len(cells) == EV4_CELL_COUNT:
      for i, mv in enumerate(cells):
        if mv:
          self.cells_mv[i] = int(mv)
    if data.get("aux_12v") is not None and self.aux_12v is None:
      self.aux_12v = float(data["aux_12v"])
    if data.get("odo_km") is not None and self.odo_km is None:
      self.odo_km = float(data["odo_km"])
    if data.get("peak_discharge_kw") is not None:
      p = float(data["peak_discharge_kw"])
      if self.peak_discharge_kw is None or p > self.peak_discharge_kw:
        self.peak_discharge_kw = p
    if data.get("peak_regen_kw") is not None:
      r = float(data["peak_regen_kw"])
      if self.peak_regen_kw is None or r > self.peak_regen_kw:
        self.peak_regen_kw = r
    if data.get("kwh_discharged") is not None:
      self.kwh_discharged = max(self.kwh_discharged, float(data["kwh_discharged"]))
    if data.get("kwh_regen") is not None:
      self.kwh_regen = max(self.kwh_regen, float(data["kwh_regen"]))
    self.last_rx_wall = float(data.get("updated_wall") or self.last_rx_wall)
    if self.last_rx_mono <= 0.0:
      self.last_rx_mono = time.monotonic()
    return True

  def maybe_write_shm(
    self,
    now: float | None = None,
    min_interval: float = 0.5,
    path: str = EV4_BATT_SHM_PATH,
  ) -> bool:
    if not self._dirty or self.last_rx_mono <= 0.0:
      return False
    now_mono = time.monotonic() if now is None else float(now)
    if now_mono - self._last_shm_write_mono < min_interval:
      return False
    parent = os.path.dirname(path)
    if not parent or not os.path.isdir(parent):
      return False
    payload = self.to_dict(now_mono)
    tmp_path = f"{path}.tmp.{os.getpid()}"
    try:
      with open(tmp_path, "w", encoding="utf-8") as f:
        f.write(json.dumps(payload, separators=(",", ":")))
      os.replace(tmp_path, path)
      self._last_shm_write_mono = now_mono
      self._dirty = False
      return True
    except Exception:
      try:
        if os.path.exists(tmp_path):
          os.unlink(tmp_path)
      except Exception:
        pass
      return False


def read_ev4_battery_shm(
  path: str = EV4_BATT_SHM_PATH,
  max_age_s: float = 15.0,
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
