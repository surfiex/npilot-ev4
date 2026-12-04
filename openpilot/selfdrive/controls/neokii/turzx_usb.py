#!/usr/bin/env python3
from __future__ import annotations

import errno
from io import BytesIO
import platform
import struct
import threading
import time
from typing import Any

from Crypto.Cipher import DES
from PIL import Image

TURZX_VENDOR_ID = 0x1CBE
TURZX_PRODUCTS: dict[int, tuple[str, int, int]] = {
  0x0092: ("TURZX 9.2", 462, 1920),
  0x0123: ("TURZX 12.3", 720, 1920),
}

DES_KEY = b"slv3tuzx"
CMD_SYNC = 10
CMD_ORIENTATION = 13
CMD_BRIGHTNESS = 14
CMD_FPS = 15
CMD_UPLOAD_JPEG = 101
TURZX_BRIGHTNESS_MAX = 102

USB_COMMAND_TIMEOUT_MS = 1500
USB_FRAME_TIMEOUT_MS = 1500
DISCONNECT_ERRNOS = frozenset({
  errno.ENODEV,
  errno.ENXIO,
  errno.EIO,
  getattr(errno, "ESHUTDOWN", 108),
})
DISCONNECT_BACKEND_CODES = frozenset({-4})
DISCONNECT_TEXT_PATTERNS = (
  "no such device",
  "device not found",
  "disconnected",
  "entity not found",
  "device has been disconnected",
)


def build_command_header(cmd_id: int) -> bytearray:
  """Build a 500-byte unencrypted TURZX vendor command header."""
  packet = bytearray(500)
  packet[0] = cmd_id & 0xFF
  packet[2] = 0x1A
  packet[3] = 0x6D
  now = time.time()
  lt = time.localtime(now)
  midnight = time.mktime((lt.tm_year, lt.tm_mon, lt.tm_mday, 0, 0, 0, 0, 0, -1))
  ms_since_midnight = int(max(0.0, now - midnight) * 1000.0) & 0xFFFFFFFF
  packet[4:8] = struct.pack("<I", ms_since_midnight)
  return packet


def encrypt_command_packet(packet: bytearray | bytes) -> bytes:
  """Encrypt command header with TURZX DES-CBC framing (512 bytes with 0xA1 0x1A tail)."""
  raw = bytes(packet)
  padded_len = ((len(raw) + 7) // 8) * 8
  padded = raw.ljust(padded_len, b"\x00")
  cipher = DES.new(DES_KEY, DES.MODE_CBC, DES_KEY)
  encrypted = cipher.encrypt(padded)
  out = bytearray(512)
  copy_len = min(len(encrypted), 510)
  out[:copy_len] = encrypted[:copy_len]
  out[510] = 161
  out[511] = 26
  return bytes(out)


def build_jpeg_frame_payload(jpeg_bytes: bytes) -> bytes:
  """Wrap encoded JPEG bytes with encrypted TURZX CMD_UPLOAD_JPEG (101) header."""
  size = len(jpeg_bytes)
  header = build_command_header(CMD_UPLOAD_JPEG)
  header[8] = (size >> 24) & 0xFF
  header[9] = (size >> 16) & 0xFF
  header[10] = (size >> 8) & 0xFF
  header[11] = size & 0xFF
  return encrypt_command_packet(header) + jpeg_bytes


def encode_portrait_jpeg(
  landscape_img: Image.Image,
  *,
  portrait_size: tuple[int, int] = (462, 1920),
  quality: int = 92,
  subsampling: int = 0,
  max_bytes: int = 420_000,
  rotate_180: bool = False,
  buf: BytesIO | None = None,
) -> bytes:
  """Rotate 1920x462 landscape image to panel native portrait layout and encode high-clarity JPEG."""
  img = landscape_img.convert("RGB") if landscape_img.mode != "RGB" else landscape_img
  transpose_op = Image.Transpose.ROTATE_90 if rotate_180 else Image.Transpose.ROTATE_270
  rotated = img.transpose(transpose_op)
  if rotated.size != portrait_size:
    rotated = rotated.resize(portrait_size, Image.Resampling.LANCZOS)
  target = buf if buf is not None else BytesIO()
  q = max(30, min(95, int(quality)))
  sub = 0 if int(subsampling) == 0 else (1 if int(subsampling) == 1 else 2)

  for try_q in (q, min(q, 84), min(q, 74)):
    target.seek(0)
    target.truncate(0)
    rotated.save(
      target,
      format="JPEG",
      quality=try_q,
      optimize=False,
      progressive=False,
      subsampling=sub,
    )
    data = target.getvalue()
    if max_bytes <= 0 or len(data) <= max_bytes or try_q <= 74:
      return data
  return target.getvalue()


def _exception_indicates_disconnect(exc: BaseException) -> bool:
  seen: set[int] = set()
  cur: BaseException | None = exc
  while cur is not None and id(cur) not in seen:
    seen.add(id(cur))
    if getattr(cur, "errno", None) in DISCONNECT_ERRNOS:
      return True
    if getattr(cur, "backend_error_code", None) in DISCONNECT_BACKEND_CODES:
      return True
    msg = str(cur).lower()
    if any(pat in msg for pat in DISCONNECT_TEXT_PATTERNS):
      return True
    cur = cur.__cause__ or cur.__context__
  return False


class TurzxUsbDevice:
  """Lightweight libusb driver for TURZX 9.2 (0x1CBE:0x0092) and 12.3 (0x1CBE:0x0123)."""

  def __init__(self, expected_pid: int | None = None) -> None:
    self.expected_pid = expected_pid
    self._lock = threading.RLock()
    self._dev: Any = None
    self._pid: int | None = None
    self._ep_out: Any = None
    self._ep_in: Any = None
    self._brightness = 80
    self._fps = 15

  @property
  def is_connected(self) -> bool:
    return self._dev is not None and self._ep_out is not None

  @property
  def product_name(self) -> str:
    if self._pid is None:
      return ""
    info = TURZX_PRODUCTS.get(self._pid)
    return info[0] if info else f"TURZX (0x{self._pid:04x})"

  @property
  def portrait_size(self) -> tuple[int, int]:
    if self._pid in TURZX_PRODUCTS:
      _, pw, ph = TURZX_PRODUCTS[self._pid]
      return (pw, ph)
    return (462, 1920)

  @property
  def landscape_size(self) -> tuple[int, int]:
    pw, ph = self.portrait_size
    return (ph, pw)

  def _find_usb_core(self):
    import usb.core  # type: ignore
    import usb.util  # type: ignore
    return usb.core, usb.util

  def _find_backend(self):
    if platform.system() == "Windows":
      try:
        import libusb_package  # type: ignore
        return libusb_package.get_libusb1_backend()
      except Exception:
        return None
    return None

  def probe_available(self) -> int | None:
    """Return attached TURZX product ID without claiming USB interfaces, or None."""
    try:
      usb_core, _ = self._find_usb_core()
      backend = self._find_backend()
      pids = [self.expected_pid] if self.expected_pid is not None else list(TURZX_PRODUCTS)
      for pid in pids:
        dev = usb_core.find(idVendor=TURZX_VENDOR_ID, idProduct=pid, backend=backend)
        if dev is not None:
          return pid
    except Exception:
      return None
    return None

  def open(self, *, brightness: int = 80, fps: int = 15) -> bool:
    with self._lock:
      if self.is_connected:
        return True
      try:
        usb_core, usb_util = self._find_usb_core()
      except Exception:
        return False

      backend = self._find_backend()
      pids = [self.expected_pid] if self.expected_pid is not None else list(TURZX_PRODUCTS)
      found_dev = None
      found_pid: int | None = None
      for pid in pids:
        try:
          cand = usb_core.find(idVendor=TURZX_VENDOR_ID, idProduct=pid, backend=backend)
        except Exception:
          cand = None
        if cand is not None:
          found_dev = cand
          found_pid = pid
          break

      if found_dev is None or found_pid is None:
        return False

      try:
        if platform.system() == "Linux":
          try:
            if found_dev.is_kernel_driver_active(0):
              found_dev.detach_kernel_driver(0)
          except Exception:
            pass
        found_dev.set_configuration()
        usb_util.claim_interface(found_dev, 0)
        cfg = found_dev.get_active_configuration()
        intf = usb_util.find_descriptor(cfg, bInterfaceNumber=0)
        if intf is None:
          raise RuntimeError("TURZX USB interface 0 missing")
        ep_out = usb_util.find_descriptor(
          intf,
          custom_match=lambda e: usb_util.endpoint_direction(e.bEndpointAddress) == usb_util.ENDPOINT_OUT,
        )
        ep_in = usb_util.find_descriptor(
          intf,
          custom_match=lambda e: usb_util.endpoint_direction(e.bEndpointAddress) == usb_util.ENDPOINT_IN,
        )
        if ep_out is None:
          raise RuntimeError("TURZX USB OUT endpoint missing")
      except Exception:
        try:
          usb_util.dispose_resources(found_dev)
        except Exception:
          pass
        return False

      self._dev = found_dev
      self._pid = found_pid
      self._ep_out = ep_out
      self._ep_in = ep_in
      self._brightness = max(0, min(100, int(brightness)))
      self._fps = max(1, min(60, int(fps)))

      try:
        self._send_cmd(CMD_SYNC)
        time.sleep(0.12)
        self._send_cmd(CMD_FPS, {8: self._fps})
        time.sleep(0.03)
        raw_bright = int(self._brightness / 100.0 * TURZX_BRIGHTNESS_MAX)
        self._send_cmd(CMD_BRIGHTNESS, {8: raw_bright})
      except Exception:
        self._mark_disconnected()
        return False
      return True

  def _drain_in(self, attempts: int = 2, timeout_ms: int = 2) -> None:
    if self._ep_in is None:
      return
    for _ in range(attempts):
      try:
        self._ep_in.read(512, timeout_ms)
      except Exception:
        break

  def _send_cmd(self, cmd_id: int, fields: dict[int, int] | None = None) -> None:
    if self._ep_out is None:
      raise RuntimeError("TURZX USB device is not open")
    pkt = build_command_header(cmd_id)
    if fields:
      for idx, val in fields.items():
        pkt[idx] = val & 0xFF
    payload = encrypt_command_packet(pkt)
    self._drain_in(attempts=2, timeout_ms=5)
    self._ep_out.write(payload, USB_COMMAND_TIMEOUT_MS)
    self._drain_in(attempts=2, timeout_ms=5)

  def set_brightness(self, pct: int) -> None:
    val = max(0, min(100, int(pct)))
    with self._lock:
      self._brightness = val
      if not self.is_connected:
        return
      raw = int(val / 100.0 * TURZX_BRIGHTNESS_MAX)
      try:
        self._send_cmd(CMD_SYNC)
        time.sleep(0.02)
        self._send_cmd(CMD_BRIGHTNESS, {8: raw})
      except Exception as exc:
        if _exception_indicates_disconnect(exc):
          self._mark_disconnected()
        raise

  def set_fps(self, fps: int) -> None:
    val = max(1, min(60, int(fps)))
    with self._lock:
      self._fps = val
      if not self.is_connected:
        return
      try:
        self._send_cmd(CMD_SYNC)
        time.sleep(0.02)
        self._send_cmd(CMD_FPS, {8: val})
      except Exception as exc:
        if _exception_indicates_disconnect(exc):
          self._mark_disconnected()
        raise

  def send_jpeg(self, jpeg_bytes: bytes) -> None:
    with self._lock:
      if not self.is_connected:
        raise RuntimeError("TURZX USB device is not open")
      payload = build_jpeg_frame_payload(jpeg_bytes)
      try:
        self._drain_in(attempts=2, timeout_ms=2)
        self._ep_out.write(payload, USB_FRAME_TIMEOUT_MS)
      except Exception as exc:
        if _exception_indicates_disconnect(exc):
          self._mark_disconnected()
          raise RuntimeError("TURZX USB display disconnected") from exc
        raise

  def sleep_screen(self) -> None:
    with self._lock:
      if not self.is_connected:
        return
      try:
        self._send_cmd(CMD_SYNC)
        time.sleep(0.02)
        self._send_cmd(CMD_BRIGHTNESS, {8: 0})
      except Exception:
        pass

  def _mark_disconnected(self) -> None:
    dev = self._dev
    self._dev = None
    self._pid = None
    self._ep_out = None
    self._ep_in = None
    if dev is not None:
      try:
        _, usb_util = self._find_usb_core()
        usb_util.dispose_resources(dev)
      except Exception:
        pass

  def close(self) -> None:
    with self._lock:
      if self._dev is not None:
        self.sleep_screen()
      self._mark_disconnected()
