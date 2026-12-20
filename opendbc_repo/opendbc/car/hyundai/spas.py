"""Hyundai/Kia CAN-FD SPAS1/SPAS2 stock-contract validation & EV4 blinker SHM helpers.

Strictly validates exact ECAN contracts (0x165 24B, 0x16A 32B) with advancing rolling
counters and Hyundai CAN-FD CRC-16 checksums before allowing Panda piggyback output.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import time
from typing import Any

from opendbc.car import CanData
from opendbc.car.crc import CRC16_XMODEM

SPAS: dict[int, int] = {0x165: 24, 0x16A: 32}

EV4_BLINKER_DRIVER_SHM_PATH = "/dev/shm/ev4_blinker_driver.json"
EV4_ATC_STATUS_SHM_PATH = "/dev/shm/ev4_atc_status.json"

_SHM_READ_CACHE: dict[str, tuple[float | None, dict[str, Any] | None]] = {}


_SPAS_XOR = {24: 0x819D, 32: 0x9F5B}


def checksum(address: int, data: bytes | bytearray) -> int:
  crc = 0
  tbl = CRC16_XMODEM
  for b in data[2:]:
    crc = ((crc << 8) ^ tbl[(crc >> 8) ^ b]) & 0xFFFF
  crc = ((crc << 8) ^ tbl[(crc >> 8) ^ (address & 0xFF)]) & 0xFFFF
  crc = ((crc << 8) ^ tbl[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
  return crc ^ _SPAS_XOR[len(data)]


def compatible(fingerprint: dict[int, dict[int, int]], bus: int) -> bool:
  bus_fp = fingerprint.get(bus, {})
  return all(bus_fp.get(addr) == size for addr, size in SPAS.items())


def kick_compatible(fingerprint: dict[int, dict[int, int]], bus: int, camera_scc: bool) -> bool:
  """Return True when bus 0 carries verified 24B 0x165 + 32B 0x16A AND a driver stalk message (0x3E3 16B or 0x3C1 8B)."""
  bus_fp = fingerprint.get(bus, {})
  has_stalk = (bus_fp.get(0x3E3) == 16) or (bus_fp.get(0x3C1) == 8)
  return bool(camera_scc and (bus % 4 == 0) and compatible(fingerprint, bus) and has_stalk)


def frame(address: int, counter: int, direction: str | None, bus: int) -> CanData:
  if address not in SPAS:
    raise ValueError(f"Unsupported SPAS address: 0x{address:X}")
  data = bytearray(SPAS[address])
  data[2] = int(counter) & 0xFF
  if address == 0x16A:
    data[16] = {None: 0x00, "none": 0x00, "hazard": 0x20, "left": 0x60, "right": 0x80}[direction]
  data[:2] = checksum(address, data).to_bytes(2, "little")
  return CanData(address, bytes(data), bus)


def steer_frame(counter: int, mode: int, angle_deg: float, bus: int, *, byte3: int = 0x4B) -> CanData:
  """Build a 24-byte SPAS1 (0x165) RSPA steering handoff frame with Hyundai CAN-FD CRC-16.

  mode: 3=idle/exit, 4=ask/handshake, 5=active steering; angle_deg: signed (+left, -right), +/-450 deg max.
  """
  mode_i = int(mode)
  if mode_i not in (3, 4, 5):
    raise ValueError(f"Unsupported SPAS1 steering mode: {mode}")
  b3 = int(byte3)
  if b3 not in (0x48, 0x49, 0x4B):
    raise ValueError(f"Unsupported SPAS1 byte3: 0x{b3:02X}")
  raw_angle = 0 if mode_i == 3 else max(-4500, min(4500, int(round(float(angle_deg) * 10.0))))
  data = bytearray(SPAS[0x165])
  data[2] = int(counter) & 0xFF
  data[3] = b3
  data[11] = (mode_i & 0x07) << 2
  data[12:14] = raw_angle.to_bytes(2, "little", signed=True)
  data[:2] = checksum(0x165, data).to_bytes(2, "little")
  return CanData(0x165, bytes(data), bus)


@dataclass
class Stock:
  stamp: float = -math.inf
  counter: int = -1
  consecutive: int = 0


class StockMonitor:
  """Receive-only CRC/counter admission for stock 0x165/0x16A 50 Hz stream on ECAN bus 0."""

  def __init__(self, bus: int = 0) -> None:
    self.bus = int(bus)
    self.stock: dict[int, Stock] = {addr: Stock() for addr in SPAS}
    self.stock_direction: int | None = None

  def observe(self, address: int, bus: int, data: bytes | bytearray, now: float) -> None:
    if bus != self.bus or address not in SPAS:
      return
    st = self.stock[address]
    if len(data) != SPAS[address] or int.from_bytes(data[:2], "little") != checksum(address, data):
      if address == 0x16A:
        self.stock_direction = None
      st.consecutive = 0
      return
    advancing = (0.0 <= (now - st.stamp) < 0.1) and (data[2] == ((st.counter + 1) & 0xFF))
    st.consecutive = min(20, st.consecutive + 1) if advancing else 1
    st.stamp = float(now)
    st.counter = int(data[2])
    if address == 0x16A:
      self.stock_direction = int(data[16]) >> 5

  def stock_ready(self, now: float) -> bool:
    return all(s.consecutive >= 10 and (0.0 <= (now - s.stamp) < 0.1) for s in self.stock.values())

  def next_counter(self, address: int) -> int:
    st = self.stock.get(address)
    if st is None or st.counter < 0:
      return 0
    return (st.counter + 1) & 0xFF


def write_shm_json(path: str, payload: dict[str, Any]) -> bool:
  parent = os.path.dirname(path)
  if not parent or not os.path.isdir(parent):
    return False
  tmp_path = f"{path}.tmp.{os.getpid()}"
  try:
    with open(tmp_path, "w", encoding="utf-8") as f:
      f.write(json.dumps(payload, separators=(",", ":"), ensure_ascii=False))
    os.replace(tmp_path, path)
    return True
  except Exception:
    try:
      if os.path.exists(tmp_path):
        os.unlink(tmp_path)
    except Exception:
      pass
    return False


def read_shm_json(path: str, max_age_s: float = 1.5) -> dict[str, Any] | None:
  try:
    st = os.stat(path)
  except OSError:
    return None
  if max_age_s > 0.0 and (time.time() - st.st_mtime) > max_age_s:
    return None
  cached_mtime, cached_data = _SHM_READ_CACHE.get(path, (None, None))
  if cached_mtime == st.st_mtime and cached_data is not None:
    return cached_data
  try:
    with open(path, "r", encoding="utf-8") as f:
      data = json.load(f)
    if isinstance(data, dict):
      _SHM_READ_CACHE[path] = (st.st_mtime, data)
      return data
  except Exception:
    return None
  return None


def write_ev4_blinker_driver_shm(payload: dict[str, Any], path: str = EV4_BLINKER_DRIVER_SHM_PATH) -> bool:
  return write_shm_json(path, payload)


def read_ev4_blinker_driver_shm(path: str = EV4_BLINKER_DRIVER_SHM_PATH, max_age_s: float = 1.5) -> dict[str, Any] | None:
  return read_shm_json(path, max_age_s=max_age_s)


def write_ev4_atc_status_shm(payload: dict[str, Any], path: str = EV4_ATC_STATUS_SHM_PATH) -> bool:
  return write_shm_json(path, payload)


def read_ev4_atc_status_shm(path: str = EV4_ATC_STATUS_SHM_PATH, max_age_s: float = 1.5) -> dict[str, Any] | None:
  return read_shm_json(path, max_age_s=max_age_s)
