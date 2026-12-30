from __future__ import annotations

from collections import deque
import json
import os
import struct
import threading
import time
from typing import Any, Callable

EV4_BATT_CAN_ADDRS = (
  0x055, 0x120, 0x150, 0x1F5, 0x215, 0x21A, 0x225, 0x235,
  0x255, 0x2B0, 0x2B5, 0x2FA, 0x31A, 0x320, 0x33A, 0x357, 0x41C, 0x4FA,
)

try:
  from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum as _hkg_can_fd_checksum
except Exception:
  _hkg_can_fd_checksum = None


def _valid_canfd_crc16(addr: int, dat: bytes) -> bool:
  if _hkg_can_fd_checksum is None:
    return True
  return int.from_bytes(dat[:2], "little") == _hkg_can_fd_checksum(addr, None, dat)
EV4_BMS_UDS_TX_ADDR = 0x7E4
EV4_BMS_UDS_RX_ADDR = 0x7EC
EV4_BMS_UDS_FC_FRAME = b"\x30\x00\x19\x00\x00\x00\x00\x00"  # ISO-TP Flow Control: CTS, BS=0, STmin=25ms
EV4_BMS_UDS_DIDS = (0x0101, 0x0105, 0x0106, 0x0111, 0x010C, 0x010D, 0x010E)
EV4_BMS_UDS_CELL_DIDS = (0x0102, 0x0103, 0x0104, 0x010A, 0x010B, 0x010C)  # 32 cells/block (V*50 -> 20mV)
EV4_BMS_UDS_DET_DIDS = (0x0135, 0x0136)                                    # 16 modules/block (0.1%)
EV4_TPMS_UDS_ECU = 0x7A0
EV4_TPMS_UDS_DID = 0xC00B
EV4_HVAC_UDS_ECU = 0x7B3
EV4_HVAC_UDS_DID = 0x0100
EV4_BATT_SHM_PATH = "/dev/shm/ev4_battery.json"
EV4_BATT_SNAPSHOT_PATH = "/data/community/ev4_battery_snapshot.json"
EV4_BMS_UDS_CACHE_PATH = "/data/community/ev4_bms_uds_cache.json"
EV4_BMS_UDS_REQ_SHM_PATH = "/dev/shm/ev4_bms_uds_req.json"
EV4_USABLE_KWH = 81.4
EV4_CELL_COUNT = 93
EV4_BUS0_CELL_SAMPLES = 52

_SHM_CACHE_MTIME: float | None = None
_SHM_CACHE_DATA: dict[str, Any] | None = None
_SNAP_CACHE_KEY: tuple[str, float] | None = None
_SNAP_CACHE_DATA: dict[str, Any] | None = None


class _AsyncAtomicFileWriter:
  """Coalescing single-daemon-thread atomic file writer so 100 Hz card never stalls on /data ext4 I/O."""

  def __init__(self) -> None:
    self._lock = threading.Lock()
    self._event = threading.Event()
    self._pending: dict[str, tuple[str, Callable[[float], None] | None]] = {}
    self._inflight: int = 0
    self._thread: threading.Thread | None = None

  def enqueue(self, path: str, content: str, on_written: Callable[[float], None] | None = None) -> bool:
    with self._lock:
      self._pending[path] = (content, on_written)
      if self._thread is None or not self._thread.is_alive():
        self._thread = threading.Thread(target=self._run, name="ev4_batt_disk_writer", daemon=True)
        self._thread.start()
      self._event.set()
    return True

  def flush(self, timeout_s: float = 2.0) -> bool:
    deadline = time.monotonic() + max(0.05, float(timeout_s))
    while time.monotonic() < deadline:
      with self._lock:
        if not self._pending and self._inflight == 0:
          return True
      time.sleep(0.005)
    with self._lock:
      return (not self._pending) and self._inflight == 0

  @staticmethod
  def _write_once(path: str, content: str, on_written: Callable[[float], None] | None) -> None:
    parent = os.path.dirname(path)
    if parent:
      os.makedirs(parent, exist_ok=True)
    tmp = f"{path}.tmp.{os.getpid()}.{threading.get_ident()}"
    try:
      with open(tmp, "w", encoding="utf-8") as f:
        f.write(content)
      os.replace(tmp, path)
      if on_written is not None:
        try:
          on_written(os.stat(path).st_mtime)
        except OSError:
          pass
    except Exception:
      try:
        if os.path.exists(tmp):
          os.unlink(tmp)
      except Exception:
        pass

  def _run(self) -> None:
    while True:
      self._event.wait(timeout=5.0)
      self._event.clear()
      while True:
        with self._lock:
          if not self._pending:
            break
          path, (content, on_written) = self._pending.popitem()
          self._inflight += 1
        try:
          self._write_once(path, content, on_written)
        finally:
          with self._lock:
            self._inflight -= 1


_ASYNC_DISK_WRITER = _AsyncAtomicFileWriter()


def build_bms_uds_read_frame(did: int) -> bytes:
  """Build an 8-byte UDS Service 0x22 ReadDataByIdentifier request frame for EV4 BMS (0x7E4)."""
  hi = (int(did) >> 8) & 0xFF
  lo = int(did) & 0xFF
  return bytes((0x03, 0x22, hi, lo, 0x00, 0x00, 0x00, 0x00))


def request_ev4_bms_uds_refresh(path: str = EV4_BMS_UDS_REQ_SHM_PATH) -> bool:
  """Signal parked CarController to immediately re-run the EV4 BMS UDS diagnostic sweep."""
  parent = os.path.dirname(path)
  if not parent or not os.path.isdir(parent):
    return False
  tmp = f"{path}.tmp.{os.getpid()}"
  try:
    with open(tmp, "w", encoding="utf-8") as f:
      f.write(json.dumps({"wall": round(time.time(), 3), "mono": round(time.monotonic(), 3)}))
    os.replace(tmp, path)
    return True
  except Exception:
    try:
      if os.path.exists(tmp):
        os.unlink(tmp)
    except Exception:
      pass
    return False


def read_ev4_bms_uds_refresh_req(path: str = EV4_BMS_UDS_REQ_SHM_PATH, max_age_s: float = 120.0) -> float:
  """Return request wall timestamp (>0) if a fresh manual refresh was requested via web UI."""
  try:
    st = os.stat(path)
    if max_age_s > 0.0 and (time.time() - st.st_mtime) > max_age_s:
      return 0.0
    with open(path, "r", encoding="utf-8") as f:
      d = json.load(f)
    return float(d.get("wall", st.st_mtime) or st.st_mtime) if isinstance(d, dict) else 0.0
  except Exception:
    return 0.0


class Ev4BmsIsoTpReassembler:
  """Reassembles classic CAN (8B) and CAN-FD (up to 64B) ISO-TP UDS responses from EV4 BMS (0x7EC)."""

  def __init__(self) -> None:
    self._buf = bytearray()
    self._expected_len: int = 0
    self._next_seq: int = 1
    self._last_ts: float = 0.0
    self.needs_fc: bool = False

  def reset(self) -> None:
    self._buf.clear()
    self._expected_len = 0
    self._next_seq = 1
    self._last_ts = 0.0
    self.needs_fc = False

  def feed(self, dat: bytes, now: float) -> bytes | None:
    if not dat or len(dat) < 2:
      return None
    if self._expected_len > 0 and self._last_ts > 0.0 and (now - self._last_ts) > 0.8:
      self.reset()

    b0 = dat[0]
    pci_type = (b0 >> 4) & 0x0F

    # 1) Single Frame (classic 1..7B OR CAN-FD extended 2-byte header when b0 == 0x00)
    if pci_type == 0:
      sf_len = b0 & 0x0F
      if sf_len == 0:
        if len(dat) < 3:
          return None
        sf_len = dat[1]
        if sf_len <= 0 or len(dat) < 2 + sf_len:
          return None
        self.reset()
        return bytes(dat[2:2 + sf_len])
      if len(dat) < 1 + sf_len:
        return None
      self.reset()
      return bytes(dat[1:1 + sf_len])

    # 2) First Frame (multi-frame start -> signals Flow Control needed!)
    if pci_type == 1:
      total_len = ((b0 & 0x0F) << 8) | dat[1]
      hdr_len = 2
      if total_len == 0:
        if len(dat) < 7:
          return None
        total_len = int.from_bytes(dat[2:6], "big")
        hdr_len = 6
      if total_len <= 0 or total_len > 512:
        self.reset()
        return None
      self._buf = bytearray(dat[hdr_len:])
      self._expected_len = total_len
      self._next_seq = 1
      self._last_ts = now
      if len(self._buf) >= self._expected_len:
        out = bytes(self._buf[:self._expected_len])
        self.reset()
        return out
      self.needs_fc = True
      return None

    # 3) Consecutive Frame
    if pci_type == 2 and self._expected_len > 0:
      seq = b0 & 0x0F
      if seq != self._next_seq:
        self.reset()
        return None
      self._buf.extend(dat[1:])
      self._next_seq = (self._next_seq + 1) & 0x0F
      self._last_ts = now
      if len(self._buf) >= self._expected_len:
        out = bytes(self._buf[:self._expected_len])
        self.reset()
        return out
      return None

    return None


def _u16_be(b: bytes, idx: int) -> int | None:
  if idx < 0 or idx + 2 > len(b):
    return None
  return (b[idx] << 8) | b[idx + 1]


def _s16_be(b: bytes, idx: int) -> int | None:
  if idx < 0 or idx + 2 > len(b):
    return None
  return struct.unpack_from(">h", b, idx)[0]


def _s8(val: int) -> int:
  return val - 256 if val > 127 else val


def _u32_be(b: bytes, idx: int) -> int | None:
  if idx < 0 or idx + 4 > len(b):
    return None
  return (b[idx] << 24) | (b[idx + 1] << 16) | (b[idx + 2] << 8) | b[idx + 3]


def parse_hkmc_bms_uds_220101(
  payload: bytes,
  *,
  live_pack_v: float | None = None,
  live_bms_soc: float | None = None,
) -> dict[str, Any]:
  """Decode HKMC / E-GMP ccNC BMS UDS 22 01 01 (SOC/V/A, temps, cell extremes, cumulative Ah/kWh, op-time, isolation)."""
  if len(payload) < 52 or payload[:3] != b"\x62\x01\x01":
    return {}
  d = payload[3:]  # Torque Pro byte 'a' == d[0]

  # Auto-verify payload alignment against live passive Bus 0 Pack V & BMS SOC when available
  best_shift = 0
  if live_pack_v is not None or live_bms_soc is not None:
    best_score = -1
    for sh in (0, 1, -1):
      score = 0
      pv_raw = _u16_be(d, 12 + sh)
      if pv_raw is not None and live_pack_v is not None and abs(pv_raw * 0.1 - live_pack_v) <= 8.0:
        score += 2
      if 0 <= 4 + sh < len(d) and live_bms_soc is not None and abs(d[4 + sh] * 0.5 - live_bms_soc) <= 3.0:
        score += 1
      if score > best_score:
        best_score = score
        best_shift = sh
    if best_score <= 0:
      best_shift = 0

  out: dict[str, Any] = {"shift": best_shift}
  sh = best_shift

  if 0 <= 4 + sh < len(d) and 0 < d[4 + sh] <= 200:
    out["uds_bms_soc_pct"] = round(d[4 + sh] * 0.5, 1)
  cur_raw = _s16_be(d, 10 + sh)
  if cur_raw is not None and -5000 <= cur_raw <= 8000:
    out["uds_current_a"] = round(cur_raw * 0.1, 1)
  pv_raw = _u16_be(d, 12 + sh)
  if pv_raw is not None and 2000 <= pv_raw <= 9000:
    out["uds_pack_v"] = round(pv_raw * 0.1, 1)
  if 0 <= 14 + sh < len(d) and 0 <= 15 + sh < len(d):
    tmax = _s8(d[14 + sh])
    tmin = _s8(d[15 + sh])
    if _valid_temp(tmin) and _valid_temp(tmax) and tmin <= tmax + 5:
      out["uds_temp_max_c"] = float(tmax)
      out["uds_temp_min_c"] = float(tmin)
  if 0 <= 23 + sh < len(d) and 0 <= 26 + sh < len(d):
    cmax_mv = int(d[23 + sh]) * 20
    cmin_mv = int(d[25 + sh]) * 20
    if _valid_cell_mv(cmax_mv) and _valid_cell_mv(cmin_mv) and cmax_mv >= cmin_mv:
      out["uds_cell_max_mv"] = cmax_mv
      out["uds_cell_min_mv"] = cmin_mv
  if 0 <= 29 + sh < len(d):
    aux_v = round(d[29 + sh] * 0.1, 2)
    if 8.0 <= aux_v <= 16.5:
      out["uds_aux_12v"] = aux_v

  ccc = _u32_be(d, 30 + sh)  # ae..ah: Cumulative Charge Current (0.1 Ah)
  cdc = _u32_be(d, 34 + sh)  # ai..al: Cumulative Discharge Current (0.1 Ah)
  cec = _u32_be(d, 38 + sh)  # am..ap: Cumulative Energy Charged (0.1 kWh)
  ced = _u32_be(d, 42 + sh)  # aq..at: Cumulative Energy Discharged (0.1 kWh)
  op_s = _u32_be(d, 46 + sh)  # au..ax: Cumulative Operating Time (seconds)

  if ccc is not None and 0 < ccc < 50_000_000:
    out["cum_chg_ah"] = round(ccc * 0.1, 1)
  if cdc is not None and 0 < cdc < 50_000_000:
    out["cum_dischg_ah"] = round(cdc * 0.1, 1)
  if cec is not None and 0 < cec < 50_000_000:
    out["cum_chg_kwh"] = round(cec * 0.1, 1)
  if ced is not None and 0 < ced < 50_000_000:
    out["cum_dischg_kwh"] = round(ced * 0.1, 1)
  if op_s is not None and 0 < op_s < 1_500_000_000:
    out["op_time_sec"] = int(op_s)
    out["op_time_hr"] = round(op_s / 3600.0, 1)

  iso_kohm = _u16_be(d, 57 + sh)
  if iso_kohm is not None and 0 < iso_kohm <= 65000:
    out["isolation_kohm"] = int(iso_kohm)

  # Optional module temps backup (q..t = d[16..19])
  if 16 + sh >= 0 and 20 + sh <= len(d):
    mods = [struct.unpack("<b", d[16 + sh + i:17 + sh + i])[0] for i in range(4)]
    if all(_valid_temp(t) for t in mods):
      out["uds_module_temps_c"] = mods

  return out


def parse_hkmc_bms_uds_220105(
  payload: bytes,
  *,
  live_disp_soc: float | None = None,
) -> dict[str, Any]:
  """Decode HKMC / E-GMP ccNC BMS UDS 22 01 05 (SOH, remaining kWh, avail chg/dischg kW, heater temp, disp SOC)."""
  if len(payload) < 30 or payload[:3] != b"\x62\x01\x05":
    return {}
  d = payload[3:]  # Torque Pro byte 'a' == d[0]

  best_shift = 0
  if live_disp_soc is not None:
    for sh in (0, 1, -1):
      idx_soc = 31 + sh
      if 0 <= idx_soc < len(d) and abs(d[idx_soc] * 0.5 - live_disp_soc) <= 2.5:
        soh_try = _u16_be(d, 25 + sh)
        if soh_try is not None and 500 <= soh_try <= 1050:
          best_shift = sh
          break

  sh = best_shift
  out: dict[str, Any] = {"shift": sh}

  chg_kw_raw = _u16_be(d, 16 + sh)
  if chg_kw_raw is not None and 0 < chg_kw_raw <= 50000:
    out["avail_chg_kw"] = round(chg_kw_raw / 100.0, 2)
  dis_kw_raw = _u16_be(d, 18 + sh)
  if dis_kw_raw is not None and 0 < dis_kw_raw <= 100000:
    out["avail_dischg_kw"] = round(dis_kw_raw / 100.0, 2)
  if 0 <= 23 + sh < len(d):
    htr = _s8(d[23 + sh])
    if -40 <= htr <= 100 and (htr != 0 or chg_kw_raw or dis_kw_raw):
      out["batt_heater_temp_c"] = float(htr)

  soh_raw = _u16_be(d, 25 + sh)  # z..aa: SOH (0.1%)
  if soh_raw is not None and 500 <= soh_raw <= 1050:
    out["soh_pct"] = round(min(100.0, soh_raw * 0.1), 1)
  if 0 <= 27 + sh < len(d) and 1 <= d[27 + sh] <= 192:
    out["soh_max_det_cell"] = int(d[27 + sh])

  # Verified ccNC / E-GMP 22 01 05 bytes 28..29: Remaining Energy (Wh * 2 -> kWh)
  rem_raw = _u16_be(d, 28 + sh)
  if rem_raw is not None and 0 < rem_raw <= 65000:
    rem_kwh = round((rem_raw * 2.0) / 1000.0, 2)
    if 0.1 <= rem_kwh <= 130.0:
      out["remaining_kwh"] = rem_kwh

  if 0 <= 30 + sh < len(d) and 1 <= d[30 + sh] <= 192:
    out["soh_min_det_cell"] = int(d[30 + sh])
  if 0 <= 31 + sh < len(d) and 0 < d[31 + sh] <= 200:
    out["uds_disp_soc_pct"] = round(d[31 + sh] * 0.5, 1)
  return out


def parse_hkmc_bms_uds_cells(did: int, payload: bytes) -> dict[int, int]:
  """Decode HKMC / E-GMP BMS UDS 22 01 02/03/04/0A/0B/0C (32 cells per block, V*50 -> 20 mV steps)."""
  if did not in EV4_BMS_UDS_CELL_DIDS or len(payload) < 39 or payload[0] != 0x62:
    return {}
  resp_did = (payload[1] << 8) | payload[2]
  if resp_did != did:
    return {}
  block_idx = EV4_BMS_UDS_CELL_DIDS.index(did)
  d = payload[3:]
  if len(d) < 36:
    return {}
  out: dict[int, int] = {}
  base = block_idx * 32
  for i in range(32):
    c_idx = base + i
    if c_idx >= EV4_CELL_COUNT:
      break
    mv = int(d[4 + i]) * 20
    if _valid_cell_mv(mv):
      out[c_idx] = mv
  return out


def parse_hkmc_bms_uds_det(did: int, payload: bytes) -> dict[int, float]:
  """Decode HKMC / E-GMP BMS UDS 22 01 35/36 (per-module SOH deterioration %, odd slots at 6 + 4*i)."""
  if did not in EV4_BMS_UDS_DET_DIDS or len(payload) < 71 or payload[0] != 0x62:
    return {}
  resp_did = (payload[1] << 8) | payload[2]
  if resp_did != did:
    return {}
  block_idx = EV4_BMS_UDS_DET_DIDS.index(did)
  d = payload[3:]
  if len(d) < 68:
    return {}
  out: dict[int, float] = {}
  base = block_idx * 16
  for i in range(16):
    raw = _u16_be(d, 6 + 4 * i)
    if raw is not None and 500 <= raw <= 1005:
      out[base + i] = round(min(100.0, raw / 10.0), 1)
  return out


def parse_hkmc_tpms_c00b(payload: bytes) -> list[dict[str, Any]]:
  """Decode HKMC ccNC BDC/TPMS 0x7A0 22 C0 0B: FL, FR, RL, RR pressure (psi*5) & temp (C+50)."""
  if len(payload) < 24 or payload[:3] != b"\x62\xC0\x0B":
    return []
  d = payload[3:]
  if len(d) < 21:
    return []
  labels = ("FL", "FR", "RL", "RR")
  out: list[dict[str, Any]] = []
  for i, pos in enumerate(labels):
    psi = round(d[4 + 5 * i] / 5.0, 1)
    temp_c = int(d[5 + 5 * i]) - 50
    out.append({"pos": pos, "psi": psi if 0.0 < psi <= 80.0 else None, "temp_c": temp_c if -40 <= temp_c <= 120 else None})
  if not any(w["psi"] is not None for w in out):
    return []
  return out


def parse_hkmc_hvac_0100(payload: bytes) -> dict[str, float]:
  """Decode HKMC FATC/HVAC 0x7B3 22 01 00: indoor & outdoor temperature (0.5 C offset -40)."""
  if len(payload) < 10 or payload[:3] != b"\x62\x01\x00":
    return {}
  d = payload[3:]
  if len(d) < 7:
    return {}
  out: dict[str, float] = {}
  indoor = round(d[5] / 2.0 - 40.0, 1)
  outdoor = round(d[6] / 2.0 - 40.0, 1)
  if -40.0 <= indoor <= 80.0:
    out["obd_hvac_indoor_c"] = indoor
  if -40.0 <= outdoor <= 80.0:
    out["obd_hvac_outdoor_c"] = outdoor
  return out


def parse_hkmc_bms_uds_charge_counts(did: int, payload: bytes) -> dict[str, Any]:
  """Decode HKMC / E-GMP / Kia EV4 ccNC DC quick & AC normal charge session counters from DID 0x0111."""
  if len(payload) < 12 or payload[0] != 0x62:
    return {}
  resp_did = (payload[1] << 8) | payload[2]
  if resp_did != did:
    return {}
  d = payload[3:]
  out: dict[str, Any] = {}
  if did == 0x0111 and len(d) >= 12:
    # 1) Verified Kia EV4 ccNC BMS DID 0x0111: 4B header (0xFBFF0001) + uint32_be AC normal + uint32_be DC quick counts
    if d[:2] == b"\xfb\xff":
      ac_cnt = _u32_be(d, 4)
      dc_cnt = _u32_be(d, 8)
      if ac_cnt is not None and dc_cnt is not None and ac_cnt <= 50000 and dc_cnt <= 50000 and (ac_cnt + dc_cnt) > 0:
        out["normal_charge_count"] = int(ac_cnt)
        out["quick_charge_count"] = int(dc_cnt)
    # 2) Legacy HKMC E-GMP extended charge counter block: 4B 0xFFFFFFFF header + uint16_be normal/quick counts
    elif d[:4] == b"\xff\xff\xff\xff":
      ac_cnt = _u16_be(d, 4)
      dc_cnt = _u16_be(d, 6)
      if ac_cnt is not None and dc_cnt is not None and ac_cnt <= 20000 and dc_cnt <= 20000 and (ac_cnt + dc_cnt) > 0:
        out["normal_charge_count"] = int(ac_cnt)
        out["quick_charge_count"] = int(dc_cnt)
  return out


def _valid_temp(val: int) -> bool:
  return -40 <= val <= 85


def _valid_cell_mv(mv: int) -> bool:
  return 2000 <= mv <= 4600


class Ev4BatteryDecoder:
  """Pure-Python decoder for verified Kia EV4 Bus 0 CAN-FD BMS frames."""

  def __init__(
    self,
    *,
    uds_cache_path: str | None = EV4_BMS_UDS_CACHE_PATH,
    snapshot_path: str | None = EV4_BATT_SNAPSHOT_PATH,
    async_disk: bool = False,
  ) -> None:
    self._async_disk: bool = bool(async_disk)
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
    self.cell_temps_c: list[float] = []
    self.cell_max_mv: int = 0
    self.cell_min_mv: int = 0
    self.cells_mv: list[int] = [0] * EV4_CELL_COUNT
    self.aux_12v: float | None = None
    self.aux_12v_fine_v: float | None = None
    self.illumination_raw: int | None = None
    self.cluster_cons_kwh100: float | None = None
    self.cluster_eff_km_kwh: float | None = None
    self.pack_throughput_kwh: float | None = None
    self.chg_state: int = 0
    self.chg_voltage_v: float | None = None
    self.chg_current_a: float | None = None
    self.chg_power_kw: float | None = None
    self.chg_current_limit_a: float | None = None
    self.chg_remain_min: int | None = None
    self.odo_km: float | None = None
    self.peak_discharge_kw: float | None = None
    self.peak_regen_kw: float | None = None
    self.kwh_discharged: float = 0.0
    self.kwh_regen: float = 0.0
    self.kw_history: deque[tuple[float, float]] = deque(maxlen=90)

    # EV4 BMS UDS (0x7E4 -> 0x7EC) & OBD-II lifetime health, 93-cell & TPMS diagnostics (persisted across reboots)
    self.soh_pct: float | None = None
    self.soh_max_det_cell: int | None = None
    self.soh_min_det_pct: float | None = None
    self.soh_min_det_cell: int | None = None
    self.remaining_kwh: float | None = None
    self.avail_chg_kw: float | None = None
    self.avail_dischg_kw: float | None = None
    self.batt_heater_temp_c: float | None = None
    self.isolation_kohm: int | None = None
    self.module_det_pct: list[float] = []
    self._module_det_map: dict[int, float] = {}
    self.obd_tpms: list[dict[str, Any]] = []
    self.obd_hvac_indoor_c: float | None = None
    self.obd_hvac_outdoor_c: float | None = None
    self.hvac_indoor_c: float | None = None
    self.hvac_outdoor_c: float | None = None
    self.hvac_source: str = ""
    self.obd_source: str = ""
    self.obd_cells_mv: list[int] = [0] * EV4_CELL_COUNT
    self.op_time_sec: int | None = None
    self.op_time_hr: float | None = None
    self.cum_chg_kwh: float | None = None
    self.cum_dischg_kwh: float | None = None
    self.cum_chg_ah: float | None = None
    self.cum_dischg_ah: float | None = None
    self.quick_charge_count: int | None = None
    self.normal_charge_count: int | None = None
    self.uds_updated_wall: float = 0.0
    self.uds_status: str = "pending"   # "pending" | "ok" | "no_reply"
    self.uds_bus: int | None = None
    self.uds_bus1_tried: bool = False
    self.uds_raw_dids: dict[str, str] = {}
    self._uds_cache_path: str | None = uds_cache_path
    self._uds_cache_mtime: float = 0.0
    self._uds_isotp = Ev4BmsIsoTpReassembler()
    self._uds_pending_fc: bool = False
    self._uds_pending_fc_bus: int | None = None
    self._uds_last_did_rx_mono: float = 0.0
    self._uds_last_rx_did: int = 0

    self.last_rx_mono: float = 0.0
    self.last_rx_wall: float = 0.0
    self._last_power_mono: float = 0.0
    self._last_history_mono: float = 0.0
    self._last_shm_write_mono: float = 0.0
    self._snapshot_path: str | None = snapshot_path
    self._last_snapshot_write_mono: float = 0.0
    self._last_snapshot_key: tuple[Any, ...] | None = None
    self._dirty: bool = False

    if self._uds_cache_path:
      self.load_uds_cache(self._uds_cache_path)

  def load_uds_cache(self, path: str | None = None, *, only_if_newer: bool = False) -> bool:
    p = path or self._uds_cache_path
    if not p or not os.path.isfile(p):
      return False
    try:
      st = os.stat(p)
      if only_if_newer and st.st_mtime <= self._uds_cache_mtime:
        return False
      with open(p, "r", encoding="utf-8") as f:
        d = json.load(f)
      if not isinstance(d, dict):
        return False
      self._uds_cache_mtime = st.st_mtime
      self._apply_uds_dict(d)
      return True
    except Exception:
      return False

  def save_uds_cache(self, path: str | None = None) -> bool:
    p = path or self._uds_cache_path
    if not p:
      return False
    payload = {
      "soh_pct": self.soh_pct,
      "soh_max_det_cell": self.soh_max_det_cell,
      "soh_min_det_pct": self.soh_min_det_pct,
      "soh_min_det_cell": self.soh_min_det_cell,
      "remaining_kwh": self.remaining_kwh,
      "avail_chg_kw": self.avail_chg_kw,
      "avail_dischg_kw": self.avail_dischg_kw,
      "batt_heater_temp_c": self.batt_heater_temp_c,
      "isolation_kohm": self.isolation_kohm,
      "module_det_pct": list(self.module_det_pct),
      "obd_tpms": list(self.obd_tpms),
      "obd_hvac_indoor_c": self.obd_hvac_indoor_c,
      "obd_hvac_outdoor_c": self.obd_hvac_outdoor_c,
      "hvac_indoor_c": self.hvac_indoor_c if self.hvac_indoor_c is not None else self.obd_hvac_indoor_c,
      "hvac_outdoor_c": self.hvac_outdoor_c if self.hvac_outdoor_c is not None else self.obd_hvac_outdoor_c,
      "hvac_source": self.hvac_source or ("obd" if (self.obd_hvac_indoor_c is not None or self.obd_hvac_outdoor_c is not None) else ""),
      "obd_source": self.obd_source,
      "obd_cells_mv": list(self.obd_cells_mv) if any(self.obd_cells_mv) else [],
      "op_time_sec": self.op_time_sec,
      "op_time_hr": self.op_time_hr,
      "cum_chg_kwh": self.cum_chg_kwh,
      "cum_dischg_kwh": self.cum_dischg_kwh,
      "cum_chg_ah": self.cum_chg_ah,
      "cum_dischg_ah": self.cum_dischg_ah,
      "quick_charge_count": self.quick_charge_count,
      "normal_charge_count": self.normal_charge_count,
      "uds_updated_wall": self.uds_updated_wall,
      "uds_status": self.uds_status,
      "uds_bus": self.uds_bus,
      "uds_bus1_tried": self.uds_bus1_tried,
      "uds_raw_dids": dict(self.uds_raw_dids),
    }
    content = json.dumps(payload, indent=2)
    if self._async_disk:
      def _upd_mtime(mt: float) -> None:
        self._uds_cache_mtime = mt
      return _ASYNC_DISK_WRITER.enqueue(p, content, on_written=_upd_mtime)
    parent = os.path.dirname(p)
    if parent:
      try:
        os.makedirs(parent, exist_ok=True)
      except Exception:
        return False
    tmp = f"{p}.tmp.{os.getpid()}"
    try:
      with open(tmp, "w", encoding="utf-8") as f:
        f.write(content)
      os.replace(tmp, p)
      try:
        self._uds_cache_mtime = os.stat(p).st_mtime
      except OSError:
        pass
      return True
    except Exception:
      try:
        if os.path.exists(tmp):
          os.unlink(tmp)
      except Exception:
        pass
      return False

  def _apply_uds_dict(self, data: dict[str, Any]) -> None:
    if data.get("soh_pct") is not None:
      self.soh_pct = float(data["soh_pct"])
    if data.get("soh_max_det_cell") is not None:
      self.soh_max_det_cell = int(data["soh_max_det_cell"])
    if data.get("soh_min_det_pct") is not None:
      self.soh_min_det_pct = float(data["soh_min_det_pct"])
    if data.get("soh_min_det_cell") is not None:
      self.soh_min_det_cell = int(data["soh_min_det_cell"])
    if data.get("remaining_kwh") is not None:
      self.remaining_kwh = round(float(data["remaining_kwh"]), 2)
    if data.get("avail_chg_kw") is not None:
      self.avail_chg_kw = round(float(data["avail_chg_kw"]), 2)
    if data.get("avail_dischg_kw") is not None:
      self.avail_dischg_kw = round(float(data["avail_dischg_kw"]), 2)
    if data.get("batt_heater_temp_c") is not None:
      self.batt_heater_temp_c = round(float(data["batt_heater_temp_c"]), 1)
    if data.get("isolation_kohm") is not None:
      self.isolation_kohm = int(data["isolation_kohm"])
    mdet = data.get("module_det_pct")
    if isinstance(mdet, list) and mdet:
      self.module_det_pct = [round(float(x), 1) for x in mdet if x is not None]
    tpms = data.get("obd_tpms")
    if isinstance(tpms, list) and tpms:
      self.obd_tpms = [dict(w) for w in tpms if isinstance(w, dict)]
    if data.get("obd_hvac_indoor_c") is not None:
      self.obd_hvac_indoor_c = round(float(data["obd_hvac_indoor_c"]), 1)
    if data.get("obd_hvac_outdoor_c") is not None:
      self.obd_hvac_outdoor_c = round(float(data["obd_hvac_outdoor_c"]), 1)
    if data.get("obd_source"):
      self.obd_source = str(data["obd_source"])
    ocells = data.get("obd_cells_mv")
    if isinstance(ocells, list) and len(ocells) == EV4_CELL_COUNT:
      for i, mv in enumerate(ocells):
        mvi = int(mv or 0)
        if _valid_cell_mv(mvi):
          self.obd_cells_mv[i] = mvi
          if self.cells_mv[i] == 0:
            self.cells_mv[i] = mvi
    if data.get("op_time_sec") is not None:
      self.op_time_sec = int(data["op_time_sec"])
    if data.get("op_time_hr") is not None:
      self.op_time_hr = float(data["op_time_hr"])
    if data.get("cum_chg_kwh") is not None:
      self.cum_chg_kwh = float(data["cum_chg_kwh"])
    if data.get("cum_dischg_kwh") is not None:
      self.cum_dischg_kwh = float(data["cum_dischg_kwh"])
    if data.get("cum_chg_ah") is not None:
      self.cum_chg_ah = float(data["cum_chg_ah"])
    if data.get("cum_dischg_ah") is not None:
      self.cum_dischg_ah = float(data["cum_dischg_ah"])
    if data.get("quick_charge_count") is not None:
      self.quick_charge_count = int(data["quick_charge_count"])
    if data.get("normal_charge_count") is not None:
      self.normal_charge_count = int(data["normal_charge_count"])
    if data.get("uds_updated_wall"):
      self.uds_updated_wall = float(data["uds_updated_wall"])
    st_val = data.get("uds_status")
    if st_val and (st_val == "ok" or self.uds_status != "ok"):
      self.uds_status = str(st_val)
    if data.get("uds_bus") is not None:
      self.uds_bus = int(data["uds_bus"])
    if "uds_bus1_tried" in data:
      self.uds_bus1_tried = bool(data["uds_bus1_tried"])
    raw_d = data.get("uds_raw_dids")
    if isinstance(raw_d, dict):
      for k, v in raw_d.items():
        if isinstance(k, str) and isinstance(v, str):
          self.uds_raw_dids[k] = v
    if (self.normal_charge_count is None or self.quick_charge_count is None) and self.uds_raw_dids.get("0111"):
      try:
        parsed_111 = parse_hkmc_bms_uds_charge_counts(0x0111, bytes.fromhex(self.uds_raw_dids["0111"]))
        if self.normal_charge_count is None and parsed_111.get("normal_charge_count") is not None:
          self.normal_charge_count = int(parsed_111["normal_charge_count"])
        if self.quick_charge_count is None and parsed_111.get("quick_charge_count") is not None:
          self.quick_charge_count = int(parsed_111["quick_charge_count"])
      except Exception:
        pass

  def pop_pending_fc(self) -> bool:
    if self._uds_pending_fc:
      self._uds_pending_fc = False
      self._uds_pending_fc_bus = None
      return True
    return False

  def pop_pending_fc_bus(self, default_bus: int = 0) -> int | None:
    if self._uds_pending_fc:
      self._uds_pending_fc = False
      bus = default_bus if self._uds_pending_fc_bus is None else self._uds_pending_fc_bus
      self._uds_pending_fc_bus = None
      return int(bus)
    return None

  def mark_uds_no_reply(self, *, bus1_tried: bool = False) -> None:
    changed = False
    if bus1_tried and not self.uds_bus1_tried:
      self.uds_bus1_tried = True
      changed = True
    if self.uds_status == "pending":
      self.uds_status = "no_reply"
      changed = True
    if changed:
      self._dirty = True
      self.save_uds_cache()

  def feed_uds_rx(self, dat: bytes, now: float | None = None, *, bus: int | None = None) -> bool:
    """Feed a raw 0x7EC ISO-TP frame from EV4 BMS (Bus 0 or Bus 1); returns True when a full UDS message is decoded."""
    now_mono = time.monotonic() if now is None else float(now)
    payload = self._uds_isotp.feed(dat, now_mono)
    if self._uds_isotp.needs_fc:
      self._uds_pending_fc = True
      self._uds_pending_fc_bus = bus
      self._uds_isotp.needs_fc = False
    if payload is None or len(payload) < 3:
      return False

    # Negative response (0x7F 0x22 NRC): mark DID completed so poller advances cleanly
    if payload[0] == 0x7F and payload[1] == 0x22:
      self._uds_last_did_rx_mono = now_mono
      self._uds_last_rx_did = -1
      return False

    if payload[0] != 0x62:
      return False

    did = (payload[1] << 8) | payload[2]
    did_key = f"{did:04x}"
    self.uds_raw_dids[did_key] = payload.hex()
    self._uds_last_did_rx_mono = now_mono
    self._uds_last_rx_did = did
    self.uds_status = "ok"
    if bus is not None:
      self.uds_bus = int(bus)
      if int(bus) == 1:
        self.uds_bus1_tried = True
    self.uds_updated_wall = time.time()

    if did == 0x0101:
      parsed = parse_hkmc_bms_uds_220101(payload, live_pack_v=self.pack_v, live_bms_soc=self.bms_soc_pct)
      if parsed:
        self._apply_uds_dict(parsed)
        if not self.module_temps_c and parsed.get("uds_module_temps_c"):
          self.module_temps_c = list(parsed["uds_module_temps_c"])
          self._refresh_temp_summary()
    elif did == 0x0105:
      parsed = parse_hkmc_bms_uds_220105(payload, live_disp_soc=self.soc_pct)
      if parsed:
        self._apply_uds_dict(parsed)
    else:
      parsed = parse_hkmc_bms_uds_charge_counts(did, payload)
      if parsed:
        self._apply_uds_dict(parsed)

    self.last_rx_mono = max(self.last_rx_mono, now_mono)
    self.last_rx_wall = max(self.last_rx_wall, self.uds_updated_wall)
    self._dirty = True
    self.save_uds_cache()
    return True

  def ingest_uds_reply(
    self,
    ecu: int,
    did: int,
    payload: bytes,
    *,
    source: str = "obd",
    now: float | None = None,
    save: bool = True,
  ) -> bool:
    """Ingest a complete UDS 0x62 reply from ELM327 OBD (BLE/SPP/TCP/USB) or HTTP ingest.

    Accepts either full payload starting with `62 <hi> <lo>` OR body bytes after the echo.
    """
    if not payload:
      return False
    echo = bytes((0x62, (int(did) >> 8) & 0xFF, int(did) & 0xFF))
    full = bytes(payload) if payload[:3] == echo else (echo + bytes(payload))
    now_mono = time.monotonic() if now is None else float(now)
    now_wall = time.time()
    ecu_i = int(ecu)
    did_i = int(did)
    decoded = False

    if ecu_i == EV4_BMS_UDS_TX_ADDR:
      did_key = f"{did_i:04x}"
      self.uds_raw_dids[did_key] = full.hex()
      if did_i == 0x0101:
        parsed = parse_hkmc_bms_uds_220101(full, live_pack_v=self.pack_v, live_bms_soc=self.bms_soc_pct)
        if parsed:
          self._apply_uds_dict(parsed)
          if self.bms_soc_pct is None and parsed.get("uds_bms_soc_pct") is not None:
            self.bms_soc_pct = float(parsed["uds_bms_soc_pct"])
          if self.pack_v is None and parsed.get("uds_pack_v") is not None:
            self.pack_v = float(parsed["uds_pack_v"])
          if self.current_a is None and parsed.get("uds_current_a") is not None:
            self.current_a = float(parsed["uds_current_a"])
            self._update_power(now_mono)
          if self.temp_min_c is None and parsed.get("uds_temp_min_c") is not None:
            self.temp_min_c = float(parsed["uds_temp_min_c"])
          if self.temp_max_c is None and parsed.get("uds_temp_max_c") is not None:
            self.temp_max_c = float(parsed["uds_temp_max_c"])
          if not self.module_temps_c and parsed.get("uds_module_temps_c"):
            self.module_temps_c = list(parsed["uds_module_temps_c"])
          self._refresh_temp_summary()
          if self.cell_max_mv == 0 and parsed.get("uds_cell_max_mv"):
            self.cell_max_mv = int(parsed["uds_cell_max_mv"])
          if self.cell_min_mv == 0 and parsed.get("uds_cell_min_mv"):
            self.cell_min_mv = int(parsed["uds_cell_min_mv"])
          if self.aux_12v is None and parsed.get("uds_aux_12v") is not None:
            self.set_aux_12v(parsed["uds_aux_12v"])
          decoded = True
      elif did_i == 0x0105:
        parsed = parse_hkmc_bms_uds_220105(full, live_disp_soc=self.soc_pct)
        if parsed:
          self._apply_uds_dict(parsed)
          if self.soc_pct is None and parsed.get("uds_disp_soc_pct") is not None:
            self.soc_pct = float(parsed["uds_disp_soc_pct"])
            self.soc_source = "obd"
            if self.start_soc_pct is None:
              self.start_soc_pct = self.soc_pct
          decoded = True
      elif did_i in EV4_BMS_UDS_CELL_DIDS:
        cell_map = parse_hkmc_bms_uds_cells(did_i, full)
        if cell_map:
          for c_idx, mv in cell_map.items():
            self.obd_cells_mv[c_idx] = mv
            # Preserve higher-resolution 1mV passive Bus 0 reading when present; fill all remaining cells via OBD!
            if self.cells_mv[c_idx] == 0:
              self.cells_mv[c_idx] = mv
          decoded = True
      elif did_i in EV4_BMS_UDS_DET_DIDS:
        det_map = parse_hkmc_bms_uds_det(did_i, full)
        if det_map:
          self._module_det_map.update(det_map)
          max_k = max(self._module_det_map.keys())
          self.module_det_pct = [self._module_det_map.get(i, 100.0) for i in range(max_k + 1)]
          decoded = True
      else:
        parsed = parse_hkmc_bms_uds_charge_counts(did_i, full)
        if parsed:
          self._apply_uds_dict(parsed)
          decoded = True
    elif ecu_i == EV4_TPMS_UDS_ECU and did_i == EV4_TPMS_UDS_DID:
      wheels = parse_hkmc_tpms_c00b(full)
      if wheels:
        self.obd_tpms = wheels
        self.uds_raw_dids[f"7a0_{did_i:04x}"] = full.hex()
        decoded = True
    elif ecu_i == EV4_HVAC_UDS_ECU and did_i == EV4_HVAC_UDS_DID:
      hvac = parse_hkmc_hvac_0100(full)
      if hvac:
        self._apply_uds_dict(hvac)
        self.uds_raw_dids[f"7b3_{did_i:04x}"] = full.hex()
        decoded = True

    if decoded:
      self.uds_status = "ok"
      self.obd_source = str(source or "obd")
      self.uds_updated_wall = now_wall
      self.last_rx_mono = max(self.last_rx_mono, now_mono)
      self.last_rx_wall = max(self.last_rx_wall, now_wall)
      self._dirty = True
      if save:
        self.save_uds_cache()
    return decoded

  def ingest_obd_payload(self, data: dict[str, Any], *, source: str = "http") -> dict[str, Any]:
    """Ingest external OBD frames (`frames: [{ecu, did, hex}]`) or decoded JSON metrics into cache."""
    if not isinstance(data, dict):
      return {"ingested": 0, "uds_status": self.uds_status}
    count = 0
    src = str(data.get("source") or source or "http")
    frames = data.get("frames")
    if not isinstance(frames, list) and ("hex" in data and "did" in data):
      frames = [data]
    if isinstance(frames, list):
      for fr in frames:
        if not isinstance(fr, dict):
          continue
        try:
          ecu_v = fr.get("ecu", EV4_BMS_UDS_TX_ADDR)
          ecu = int(str(ecu_v), 16) if isinstance(ecu_v, str) else int(ecu_v)
          did_v = fr.get("did", 0)
          did = int(str(did_v), 16) if isinstance(did_v, str) else int(did_v)
          hx = str(fr.get("hex") or "").replace(" ", "").replace("\n", "").strip()
          raw = bytes.fromhex(hx)
        except Exception:
          continue
        if self.ingest_uds_reply(ecu, did, raw, source=src, save=False):
          count += 1

    # Also support direct decoded metric injection (e.g. from Car Scanner / Torque companion script)
    direct_keys = (
      "soh_pct", "soh_max_det_cell", "soh_min_det_cell", "remaining_kwh",
      "avail_chg_kw", "avail_dischg_kw", "batt_heater_temp_c", "isolation_kohm",
      "module_det_pct", "obd_tpms", "obd_hvac_indoor_c", "obd_hvac_outdoor_c",
      "op_time_sec", "op_time_hr", "cum_chg_kwh", "cum_dischg_kwh",
      "cum_chg_ah", "cum_dischg_ah", "quick_charge_count", "normal_charge_count",
    )
    direct_patch = {k: data[k] for k in direct_keys if data.get(k) is not None}
    if isinstance(data.get("cells_mv"), list) and len(data["cells_mv"]) == EV4_CELL_COUNT:
      direct_patch["obd_cells_mv"] = data["cells_mv"]
    if direct_patch:
      self._apply_uds_dict(direct_patch)
      self.uds_status = "ok"
      self.obd_source = src
      self.uds_updated_wall = time.time()
      count += len(direct_patch)
    if data.get("soc_pct") is not None and self.soc_pct is None:
      self.soc_pct = round(float(data["soc_pct"]), 1)
    if data.get("pack_v") is not None and self.pack_v is None:
      self.pack_v = round(float(data["pack_v"]), 1)
    if data.get("aux_12v") is not None:
      self.set_aux_12v(float(data["aux_12v"]))

    if count > 0:
      self.last_rx_mono = max(self.last_rx_mono, time.monotonic())
      self.last_rx_wall = max(self.last_rx_wall, time.time())
      self._dirty = True
      self.save_uds_cache()
    return {"ingested": count, "uds_status": self.uds_status, "soh_pct": self.soh_pct, "cells_populated": sum(1 for v in self.cells_mv if v > 0)}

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
    if src in (0, 1) and addr == EV4_BMS_UDS_RX_ADDR:
      return self.feed_uds_rx(dat, now, bus=src)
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
      if not self.cell_temps_c and _valid_temp(t_min) and _valid_temp(t_max) and t_min <= t_max + 5:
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
      if len(dat) >= 29 and _valid_canfd_crc16(0x2B5, dat):
        cons = dat[27]
        if cons <= 124:
          self.cluster_cons_kwh100 = round(cons * 0.5, 1)
          updated = True
        eff = dat[28]
        if eff <= 124:
          self.cluster_eff_km_kwh = round(eff * 0.1, 1)
          updated = True

    elif addr == 0x41C and len(dat) == 16:
      # Verified Kia EV4 Bus 0 0x41C (16B, CRC16): cabin illumination sensor (50..1000; night 50..100 vs day 373..500)
      if _valid_canfd_crc16(0x41C, dat):
        illum = (int.from_bytes(dat[14:16], "little") >> 6) & 0x3FF
        if 50 <= illum <= 1000:
          self.illumination_raw = int(illum)
          updated = True

    elif addr == 0x357 and len(dat) == 32:
      # Verified Kia EV4 Bus 0 0x357 (32B, CRC16): 1 mV precision 12V low-voltage bus
      if _valid_canfd_crc16(0x357, dat):
        lv = round(int.from_bytes(dat[16:18], "little") * 0.001, 3)
        if 6.0 <= lv <= 18.0:
          self.aux_12v_fine_v = lv
          self.aux_12v = round(lv, 2)
          updated = True

    elif addr == 0x4FA and len(dat) == 32:
      # Verified Kia EV4 Bus 0 0x4FA (32B, CRC16): cumulative pack throughput (10 kWh steps)
      if _valid_canfd_crc16(0x4FA, dat):
        raw_tp = int.from_bytes(dat[3:5], "little")
        if 0 < raw_tp < 0xFFFF:
          self.pack_throughput_kwh = round(raw_tp * 10.0, 1)
          updated = True

    elif addr == 0x33A and len(dat) == 32:
      # Verified Kia EV4 Bus 0 0x33A (32B, CRC16): charger display voltage/current/power/limit
      if _valid_canfd_crc16(0x33A, dat):
        state = dat[21] & 7
        self.chg_state = int(state)
        v_word = int.from_bytes(dat[8:10], "little")
        i_word = int.from_bytes(dat[10:12], "little")
        p_raw = (int.from_bytes(dat[21:24], "little") >> 7) & 0x1FF
        lim_raw = int.from_bytes(dat[5:7], "little") & 0xFFF
        if state == 1 and (v_word & 0xF000) == 0 and (i_word & 0xF800) == 0 and (i_word & 0x7FF) > 0 and p_raw < 511:
          self.chg_voltage_v = round((v_word & 0xFFF) * 0.1, 1)
          self.chg_current_a = round((i_word & 0x7FF) * 0.1, 1)
          self.chg_power_kw = float(p_raw)
          self.chg_current_limit_a = round(lim_raw * 0.1, 1) if lim_raw != 3500 else None
        else:
          self.chg_voltage_v = None
          self.chg_current_a = None
          self.chg_power_kw = None
          self.chg_current_limit_a = None
        updated = True

    elif addr == 0x1F5 and len(dat) == 32:
      # Verified Kia EV4 Bus 0 0x1F5 (32B, CRC16): cluster charge time remaining in minutes (0 = hidden)
      if _valid_canfd_crc16(0x1F5, dat):
        mins = int.from_bytes(dat[21:23], "little")
        self.chg_remain_min = int(mins) if (0 < mins < 0xFFFF) else None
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

    elif addr == 0x215 and len(dat) >= 31 and dat[3] == 0x02 and dat[4] == 0x01:
      # Verified Kia EV4 Bus 0 0x215 mux (b3=2, b4=1): 13 precision pack NTC thermistors (int16_le * 0.01 C)
      temps_13 = [round(struct.unpack_from("<h", dat, 5 + i * 2)[0] * 0.01, 2) for i in range(13)]
      if all(-40.0 <= t <= 85.0 for t in temps_13):
        self.cell_temps_c = temps_13
        self.temp_min_c = round(min(temps_13), 2)
        self.temp_max_c = round(max(temps_13), 2)
        self.temp_c = round(sum(temps_13) / len(temps_13), 2)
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

    elif addr == 0x2B0 and len(dat) >= 12:
      # Verified Kia EV4 Bus 0 0x2B0 (32B, 5Hz): dat[10] = outdoor ambient temp (0.5 C offset -40, cross-checked vs 0x7B3)
      raw_out = dat[10]
      if 0 < raw_out < 0xFE:
        t_out = round(raw_out * 0.5 - 40.0, 1)
        if -40.0 <= t_out <= 80.0:
          self.hvac_outdoor_c = t_out
          self.hvac_source = "bus0"
          updated = True

    elif addr == 0x31A and len(dat) >= 10:
      # Verified Kia EV4 Bus 0 0x31A (32B, 1Hz, DATC/HVAC): dat[8] = outdoor temp, dat[9] = cabin indoor temp (0.5 C offset -40)
      raw_out = dat[8]
      raw_in = dat[9]
      if 0 < raw_out < 0xFE:
        t_out = round(raw_out * 0.5 - 40.0, 1)
        if -40.0 <= t_out <= 80.0:
          self.hvac_outdoor_c = t_out
          self.hvac_source = "bus0"
          updated = True
      if 0 < raw_in < 0xFE:
        t_in = round(raw_in * 0.5 - 40.0, 1)
        if -40.0 <= t_in <= 80.0:
          self.hvac_indoor_c = t_in
          self.hvac_source = "bus0"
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
      "cell_temps_c": list(self.cell_temps_c),
      "temp_spread_c": round(max(self.cell_temps_c) - min(self.cell_temps_c), 2) if len(self.cell_temps_c) >= 2 else (round(self.temp_max_c - self.temp_min_c, 1) if (self.temp_min_c is not None and self.temp_max_c is not None) else None),
      "cell_max_mv": c_max,
      "cell_min_mv": c_min,
      "cell_diff_mv": self.cell_diff_mv,
      "cell_count": EV4_CELL_COUNT,
      "cell_sample_count": EV4_BUS0_CELL_SAMPLES,
      "cells_populated": cells_populated,
      "cells_mv": list(self.cells_mv),
      "aux_12v": self.aux_12v,
      "aux_12v_fine_v": self.aux_12v_fine_v,
      "illumination_raw": self.illumination_raw,
      "cluster_cons_kwh100": self.cluster_cons_kwh100,
      "cluster_eff_km_kwh": self.cluster_eff_km_kwh,
      "pack_throughput_kwh": self.pack_throughput_kwh,
      "chg_state": self.chg_state,
      "chg_voltage_v": self.chg_voltage_v,
      "chg_current_a": self.chg_current_a,
      "chg_power_kw": self.chg_power_kw,
      "chg_current_limit_a": self.chg_current_limit_a,
      "chg_remain_min": self.chg_remain_min,
      "odo_km": self.odo_km,
      "peak_discharge_kw": self.peak_discharge_kw,
      "peak_regen_kw": self.peak_regen_kw,
      "kwh_discharged": round(self.kwh_discharged, 4),
      "kwh_regen": round(self.kwh_regen, 4),
      "kw_history": [kw for _, kw in self.kw_history],
      "soh_pct": self.soh_pct,
      "soh_max_det_cell": self.soh_max_det_cell,
      "soh_min_det_pct": self.soh_min_det_pct,
      "soh_min_det_cell": self.soh_min_det_cell,
      "remaining_kwh": self.remaining_kwh,
      "avail_chg_kw": self.avail_chg_kw,
      "avail_dischg_kw": self.avail_dischg_kw,
      "batt_heater_temp_c": self.batt_heater_temp_c,
      "isolation_kohm": self.isolation_kohm,
      "module_det_pct": list(self.module_det_pct),
      "obd_tpms": list(self.obd_tpms),
      "obd_hvac_indoor_c": self.obd_hvac_indoor_c,
      "obd_hvac_outdoor_c": self.obd_hvac_outdoor_c,
      "hvac_indoor_c": self.hvac_indoor_c if self.hvac_indoor_c is not None else self.obd_hvac_indoor_c,
      "hvac_outdoor_c": self.hvac_outdoor_c if self.hvac_outdoor_c is not None else self.obd_hvac_outdoor_c,
      "hvac_source": self.hvac_source or ("obd" if (self.obd_hvac_indoor_c is not None or self.obd_hvac_outdoor_c is not None) else ""),
      "obd_source": self.obd_source,
      "op_time_sec": self.op_time_sec,
      "op_time_hr": self.op_time_hr,
      "cum_chg_kwh": self.cum_chg_kwh,
      "cum_dischg_kwh": self.cum_dischg_kwh,
      "cum_chg_ah": self.cum_chg_ah,
      "cum_dischg_ah": self.cum_dischg_ah,
      "quick_charge_count": self.quick_charge_count,
      "normal_charge_count": self.normal_charge_count,
      "uds_updated_wall": self.uds_updated_wall,
      "uds_status": self.uds_status,
      "uds_bus": self.uds_bus,
      "uds_bus1_tried": self.uds_bus1_tried,
      "uds_dids_seen": sorted(self.uds_raw_dids.keys()),
    }

  def sync_from_dict(self, data: dict[str, Any]) -> bool:
    if not isinstance(data, dict):
      return False
    self._apply_uds_dict(data)
    if not data.get("available"):
      return bool(self.soh_pct is not None or self.op_time_hr is not None or self.cum_chg_kwh is not None)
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
    ctemps = data.get("cell_temps_c")
    if isinstance(ctemps, list) and ctemps:
      self.cell_temps_c = [round(float(t), 2) for t in ctemps]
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
    if data.get("hvac_source") == "bus0":
      if data.get("hvac_indoor_c") is not None:
        self.hvac_indoor_c = round(float(data["hvac_indoor_c"]), 1)
        self.hvac_source = "bus0"
      if data.get("hvac_outdoor_c") is not None:
        self.hvac_outdoor_c = round(float(data["hvac_outdoor_c"]), 1)
        self.hvac_source = "bus0"
    if data.get("aux_12v_fine_v") is not None:
      self.aux_12v_fine_v = round(float(data["aux_12v_fine_v"]), 3)
      self.aux_12v = round(self.aux_12v_fine_v, 2)
    if data.get("illumination_raw") is not None:
      self.illumination_raw = int(data["illumination_raw"])
    if data.get("cluster_cons_kwh100") is not None:
      self.cluster_cons_kwh100 = round(float(data["cluster_cons_kwh100"]), 1)
    if data.get("cluster_eff_km_kwh") is not None:
      self.cluster_eff_km_kwh = round(float(data["cluster_eff_km_kwh"]), 1)
    if data.get("pack_throughput_kwh") is not None:
      self.pack_throughput_kwh = round(float(data["pack_throughput_kwh"]), 1)
    if "chg_state" in data and data.get("chg_state") is not None:
      self.chg_state = int(data["chg_state"])
      self.chg_voltage_v = round(float(data["chg_voltage_v"]), 1) if data.get("chg_voltage_v") is not None else None
      self.chg_current_a = round(float(data["chg_current_a"]), 1) if data.get("chg_current_a") is not None else None
      self.chg_power_kw = float(data["chg_power_kw"]) if data.get("chg_power_kw") is not None else None
      self.chg_current_limit_a = round(float(data["chg_current_limit_a"]), 1) if data.get("chg_current_limit_a") is not None else None
    if "chg_remain_min" in data:
      self.chg_remain_min = int(data["chg_remain_min"]) if data.get("chg_remain_min") is not None else None
    self.last_rx_wall = float(data.get("updated_wall") or self.last_rx_wall)
    if self.last_rx_mono <= 0.0:
      self.last_rx_mono = time.monotonic()
    return True

  def save_passive_snapshot(self, path: str | None = None) -> bool:
    p = path or self._snapshot_path
    if not p or self.soc_pct is None:
      return False
    c_max = self.effective_cell_max_mv
    c_min = self.effective_cell_min_mv
    cells_populated = sum(1 for mv in self.cells_mv if mv > 0)
    payload = {
      "usable_kwh": EV4_USABLE_KWH,
      "updated_wall": self.last_rx_wall if self.last_rx_wall > 0.0 else time.time(),
      "soc_pct": self.soc_pct,
      "bms_soc_pct": self.bms_soc_pct,
      "start_soc_pct": self.start_soc_pct,
      "pack_v": self.pack_v,
      "dte_km": self.dte_km,
      "est_eff_km_per_kwh": self.est_eff_km_per_kwh,
      "temp_min_c": self.temp_min_c,
      "temp_max_c": self.temp_max_c,
      "temp_c": self.temp_c,
      "module_temps_c": list(self.module_temps_c),
      "cell_temps_c": list(self.cell_temps_c),
      "temp_spread_c": round(max(self.cell_temps_c) - min(self.cell_temps_c), 2) if len(self.cell_temps_c) >= 2 else (round(self.temp_max_c - self.temp_min_c, 1) if (self.temp_min_c is not None and self.temp_max_c is not None) else None),
      "cell_max_mv": c_max,
      "cell_min_mv": c_min,
      "cell_diff_mv": self.cell_diff_mv,
      "cell_count": EV4_CELL_COUNT,
      "cell_sample_count": EV4_BUS0_CELL_SAMPLES,
      "cells_populated": cells_populated,
      "cells_mv": list(self.cells_mv),
      "aux_12v": self.aux_12v,
      "aux_12v_fine_v": self.aux_12v_fine_v,
      "cluster_cons_kwh100": self.cluster_cons_kwh100,
      "cluster_eff_km_kwh": self.cluster_eff_km_kwh,
      "pack_throughput_kwh": self.pack_throughput_kwh,
      "chg_state": self.chg_state,
      "chg_power_kw": self.chg_power_kw,
      "chg_remain_min": self.chg_remain_min,
      "odo_km": self.odo_km,
      "peak_discharge_kw": self.peak_discharge_kw,
      "peak_regen_kw": self.peak_regen_kw,
      "kwh_discharged": round(self.kwh_discharged, 4),
      "kwh_regen": round(self.kwh_regen, 4),
      "soh_pct": self.soh_pct,
      "soh_max_det_cell": self.soh_max_det_cell,
      "soh_min_det_pct": self.soh_min_det_pct,
      "soh_min_det_cell": self.soh_min_det_cell,
      "remaining_kwh": self.remaining_kwh,
      "avail_chg_kw": self.avail_chg_kw,
      "avail_dischg_kw": self.avail_dischg_kw,
      "batt_heater_temp_c": self.batt_heater_temp_c,
      "isolation_kohm": self.isolation_kohm,
      "module_det_pct": list(self.module_det_pct),
      "obd_tpms": list(self.obd_tpms),
      "obd_hvac_indoor_c": self.obd_hvac_indoor_c,
      "obd_hvac_outdoor_c": self.obd_hvac_outdoor_c,
      "hvac_indoor_c": self.hvac_indoor_c if self.hvac_indoor_c is not None else self.obd_hvac_indoor_c,
      "hvac_outdoor_c": self.hvac_outdoor_c if self.hvac_outdoor_c is not None else self.obd_hvac_outdoor_c,
      "hvac_source": self.hvac_source or ("obd" if (self.obd_hvac_indoor_c is not None or self.obd_hvac_outdoor_c is not None) else ""),
      "obd_source": self.obd_source,
      "op_time_sec": self.op_time_sec,
      "op_time_hr": self.op_time_hr,
      "cum_chg_kwh": self.cum_chg_kwh,
      "cum_dischg_kwh": self.cum_dischg_kwh,
      "cum_chg_ah": self.cum_chg_ah,
      "cum_dischg_ah": self.cum_dischg_ah,
      "quick_charge_count": self.quick_charge_count,
      "normal_charge_count": self.normal_charge_count,
      "uds_updated_wall": self.uds_updated_wall,
      "uds_status": self.uds_status,
      "uds_bus": self.uds_bus,
      "uds_bus1_tried": self.uds_bus1_tried,
      "uds_dids_seen": sorted(self.uds_raw_dids.keys()),
    }
    content = json.dumps(payload, separators=(",", ":"))
    if self._async_disk:
      return _ASYNC_DISK_WRITER.enqueue(p, content)
    parent = os.path.dirname(p)
    if parent:
      try:
        os.makedirs(parent, exist_ok=True)
      except Exception:
        return False
    tmp = f"{p}.tmp.{os.getpid()}"
    try:
      with open(tmp, "w", encoding="utf-8") as f:
        f.write(content)
      os.replace(tmp, p)
      return True
    except Exception:
      try:
        if os.path.exists(tmp):
          os.unlink(tmp)
      except Exception:
        pass
      return False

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
      if self._snapshot_path and self.soc_pct is not None:
        snap_key = (self.soc_pct, self.dte_km, self.effective_cell_max_mv, self.effective_cell_min_mv, self.temp_c)
        dt_snap = now_mono - self._last_snapshot_write_mono
        if (self._last_snapshot_write_mono <= 0.0
            or (snap_key != self._last_snapshot_key and dt_snap >= 5.0)
            or dt_snap >= 30.0):
          if self.save_passive_snapshot():
            self._last_snapshot_write_mono = now_mono
            self._last_snapshot_key = snap_key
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


def read_ev4_battery_snapshot(
  path: str = EV4_BATT_SNAPSHOT_PATH,
  uds_cache_path: str | None = EV4_BMS_UDS_CACHE_PATH,
) -> dict[str, Any] | None:
  """Read last persisted EV4 passive battery snapshot for parked/offroad SOC & health display."""
  global _SNAP_CACHE_KEY, _SNAP_CACHE_DATA
  data: dict[str, Any] | None = None
  try:
    st = os.stat(path)
    cache_key = (path, st.st_mtime)
    if _SNAP_CACHE_KEY == cache_key and _SNAP_CACHE_DATA is not None:
      data = dict(_SNAP_CACHE_DATA)
    else:
      with open(path, "r", encoding="utf-8") as f:
        loaded = json.load(f)
      if isinstance(loaded, dict):
        _SNAP_CACHE_KEY = cache_key
        _SNAP_CACHE_DATA = loaded
        data = dict(loaded)
  except Exception:
    return None

  if not data or data.get("soc_pct") is None:
    return None

  if uds_cache_path and os.path.isfile(uds_cache_path):
    try:
      with open(uds_cache_path, "r", encoding="utf-8") as f:
        uds = json.load(f)
      if isinstance(uds, dict):
        for k in (
          "soh_pct", "soh_max_det_cell", "soh_min_det_pct", "soh_min_det_cell",
          "remaining_kwh", "avail_chg_kw", "avail_dischg_kw", "batt_heater_temp_c",
          "isolation_kohm", "module_det_pct", "obd_tpms", "obd_hvac_indoor_c",
          "obd_hvac_outdoor_c", "obd_source",
          "op_time_sec", "op_time_hr", "cum_chg_kwh", "cum_dischg_kwh",
          "cum_chg_ah", "cum_dischg_ah", "quick_charge_count", "normal_charge_count",
          "uds_updated_wall", "uds_status", "uds_bus", "uds_bus1_tried",
        ):
          if uds.get(k) is not None and uds.get(k) != []:
            data[k] = uds[k]
        ocells = uds.get("obd_cells_mv")
        if isinstance(ocells, list) and len(ocells) == EV4_CELL_COUNT:
          cur_cells = list(data.get("cells_mv") or [0] * EV4_CELL_COUNT)
          if len(cur_cells) < EV4_CELL_COUNT:
            cur_cells.extend([0] * (EV4_CELL_COUNT - len(cur_cells)))
          for i, mv in enumerate(ocells):
            if mv and not cur_cells[i]:
              cur_cells[i] = int(mv)
          data["cells_mv"] = cur_cells
          data["cells_populated"] = sum(1 for mv in cur_cells if mv > 0)
        raw_d = uds.get("uds_raw_dids")
        if isinstance(raw_d, dict) and raw_d:
          data["uds_dids_seen"] = sorted(raw_d.keys())
          if (data.get("normal_charge_count") is None or data.get("quick_charge_count") is None) and raw_d.get("0111"):
            try:
              p111 = parse_hkmc_bms_uds_charge_counts(0x0111, bytes.fromhex(str(raw_d["0111"])))
              if data.get("normal_charge_count") is None and p111.get("normal_charge_count") is not None:
                data["normal_charge_count"] = int(p111["normal_charge_count"])
              if data.get("quick_charge_count") is None and p111.get("quick_charge_count") is not None:
                data["quick_charge_count"] = int(p111["quick_charge_count"])
            except Exception:
              pass
    except Exception:
      pass

  data.setdefault("cell_temps_c", [])
  data.setdefault("temp_spread_c", None)
  data.setdefault("cell_sample_count", EV4_BUS0_CELL_SAMPLES)
  data.setdefault("uds_bus", None)
  data.setdefault("uds_bus1_tried", False)

  updated_wall = float(data.get("updated_wall") or 0.0)
  cache_age_s = round(max(0.0, time.time() - updated_wall), 1) if updated_wall > 0.0 else None
  data["available"] = True
  data["live"] = False
  data["cached"] = True
  data["age_s"] = cache_age_s
  data["cache_age_s"] = cache_age_s
  data["current_a"] = None
  data["power_kw"] = None
  data["motor_rpm"] = None
  data["peak_motor_rpm"] = 0
  data["kw_history"] = []
  return data


def read_ev4_battery_with_fallback(
  shm_path: str = EV4_BATT_SHM_PATH,
  max_age_s: float = 15.0,
  snapshot_path: str = EV4_BATT_SNAPSHOT_PATH,
  uds_cache_path: str | None = EV4_BMS_UDS_CACHE_PATH,
) -> dict[str, Any] | None:
  """Return live EV4 battery SHM when onroad/IG-ON, or persisted snapshot when parked offroad."""
  live = read_ev4_battery_shm(path=shm_path, max_age_s=max_age_s)
  if live is not None:
    out = dict(live)
    if uds_cache_path and os.path.isfile(uds_cache_path):
      try:
        with open(uds_cache_path, "r", encoding="utf-8") as f:
          uds = json.load(f)
        if isinstance(uds, dict):
          for k in (
            "soh_pct", "soh_max_det_cell", "soh_min_det_pct", "soh_min_det_cell",
            "remaining_kwh", "avail_chg_kw", "avail_dischg_kw", "batt_heater_temp_c",
            "isolation_kohm", "module_det_pct", "obd_tpms", "obd_hvac_indoor_c",
            "obd_hvac_outdoor_c", "obd_source",
            "op_time_sec", "op_time_hr", "cum_chg_kwh", "cum_dischg_kwh",
            "cum_chg_ah", "cum_dischg_ah", "quick_charge_count", "normal_charge_count",
            "uds_updated_wall", "uds_bus", "uds_bus1_tried",
          ):
            if uds.get(k) is not None and uds.get(k) != []:
              out[k] = uds[k]
          if uds.get("uds_status") == "ok" or (uds.get("uds_status") and out.get("uds_status") != "ok"):
            out["uds_status"] = uds["uds_status"]
          ocells = uds.get("obd_cells_mv")
          if isinstance(ocells, list) and len(ocells) == EV4_CELL_COUNT:
            cur_cells = list(out.get("cells_mv") or [0] * EV4_CELL_COUNT)
            if len(cur_cells) < EV4_CELL_COUNT:
              cur_cells.extend([0] * (EV4_CELL_COUNT - len(cur_cells)))
            for i, mv in enumerate(ocells):
              if mv and not cur_cells[i]:
                cur_cells[i] = int(mv)
            out["cells_mv"] = cur_cells
            out["cells_populated"] = sum(1 for mv in cur_cells if mv > 0)
          raw_d = uds.get("uds_raw_dids")
          if isinstance(raw_d, dict) and raw_d:
            out["uds_dids_seen"] = sorted(set(out.get("uds_dids_seen") or ()) | set(raw_d.keys()))
            if (out.get("normal_charge_count") is None or out.get("quick_charge_count") is None) and raw_d.get("0111"):
              try:
                p111 = parse_hkmc_bms_uds_charge_counts(0x0111, bytes.fromhex(str(raw_d["0111"])))
                if out.get("normal_charge_count") is None and p111.get("normal_charge_count") is not None:
                  out["normal_charge_count"] = int(p111["normal_charge_count"])
                if out.get("quick_charge_count") is None and p111.get("quick_charge_count") is not None:
                  out["quick_charge_count"] = int(p111["quick_charge_count"])
              except Exception:
                pass
      except Exception:
        pass
    out["live"] = True
    out["cached"] = False
    out["cache_age_s"] = 0.0
    return out
  return read_ev4_battery_snapshot(path=snapshot_path, uds_cache_path=uds_cache_path)
