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
import numpy as np
from PIL import Image

_TURBOJPEG_CHECKED = False
_TURBOJPEG_OBJ = None


def _get_turbojpeg():
  """Lazily probe optional PyTurboJPEG / libturbojpeg SIMD encoder (falls back cleanly to Pillow)."""
  global _TURBOJPEG_CHECKED, _TURBOJPEG_OBJ
  if _TURBOJPEG_CHECKED:
    return _TURBOJPEG_OBJ
  _TURBOJPEG_CHECKED = True
  try:
    from turbojpeg import TurboJPEG
    _TURBOJPEG_OBJ = TurboJPEG()
  except Exception:
    _TURBOJPEG_OBJ = None
  return _TURBOJPEG_OBJ

TURZX_VENDOR_ID = 0x1CBE
# pid -> (display_name, native_portrait_w, native_portrait_h, visible_portrait_w)
# Verified on 9.2" TURZX V2 (0x1CBE:0x0092, fw turzx_0001_0015):
# hardware JPEG layer width is 464 (29 * 16 alignment); 462 columns are visible behind bezel.
TURZX_PRODUCTS: dict[int, tuple[str, int, int, int]] = {
  0x0092: ("TURZX 9.2", 464, 1920, 462),
  0x0088: ("TURZX 8.8", 480, 1920, 480),
  0x0123: ("TURZX 12.3", 720, 1920, 720),
}

DES_KEY = b"slv3tuzx"
CMD_SYNC = 10
CMD_ORIENTATION = 13
CMD_BRIGHTNESS = 14
CMD_FPS = 15
CMD_UPLOAD_JPEG = 101
CMD_UPLOAD_PNG = 102
CMD_STOP_PLAYBACK = 111
CMD_PLAYBACK_BUSY = 112
TURZX_BRIGHTNESS_MAX = 102

# Every TURZX reply is 512 bytes + a Zero-Length Packet (ZLP).
# Reading 1024 bytes consumes both in one transfer and prevents EP_IN/EP_OUT stalls.
USB_IN_READ_SIZE = 1024
USB_COMMAND_TIMEOUT_MS = 2500
USB_FRAME_TIMEOUT_MS = 2500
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


def _size_fields_be(size: int) -> dict[int, int]:
  return {
    8: (size >> 24) & 0xFF,
    9: (size >> 16) & 0xFF,
    10: (size >> 8) & 0xFF,
    11: size & 0xFF,
  }


def build_jpeg_frame_payload(jpeg_bytes: bytes) -> bytes:
  """Wrap encoded JPEG bytes with encrypted TURZX CMD_UPLOAD_JPEG (101) header."""
  header = build_command_header(CMD_UPLOAD_JPEG)
  for idx, val in _size_fields_be(len(jpeg_bytes)).items():
    header[idx] = val
  return encrypt_command_packet(header) + jpeg_bytes


def build_png_frame_payload(png_bytes: bytes) -> bytes:
  """Wrap encoded RGBA PNG bytes with encrypted TURZX CMD_UPLOAD_PNG (102) header."""
  header = build_command_header(CMD_UPLOAD_PNG)
  for idx, val in _size_fields_be(len(png_bytes)).items():
    header[idx] = val
  return encrypt_command_packet(header) + png_bytes


def encode_transparent_overlay_png(portrait_size: tuple[int, int] = (464, 1920)) -> bytes:
  """Encode a fully transparent RGBA PNG to clear the upper PNG overlay layer."""
  buf = BytesIO()
  Image.new("RGBA", portrait_size, (0, 0, 0, 0)).save(buf, format="PNG", compress_level=1)
  return buf.getvalue()


def encode_portrait_jpeg(
  landscape_img: Image.Image,
  *,
  portrait_size: tuple[int, int] = (464, 1920),
  quality: int = 84,
  subsampling: int = 2,
  max_bytes: int = 900_000,
  rotate_180: bool = False,
  buf: BytesIO | None = None,
  pad_canvas: Image.Image | None = None,
  zone_keys: tuple[Any, Any] | None = None,
  zone_cache: dict[str, Any] | None = None,
) -> bytes:
  """Rotate 1920x462 landscape image to panel native portrait layout (padded to 16px width alignment).

  When Page-1 dirty zone_keys=(left_key, right_key) + zone_cache + pad_canvas are supplied,
  left (0..528) and right (1392..1920) panels are rotated only when dirty, rotating only the
  864x462 center stage on steady frames (bit-for-bit identical pixels, ~62% faster rotation!).
  """
  img = landscape_img.convert("RGB") if landscape_img.mode != "RGB" else landscape_img
  transpose_op = Image.Transpose.ROTATE_90 if rotate_180 else Image.Transpose.ROTATE_270
  pw, ph = portrait_size
  can_split = (
    zone_keys is not None
    and zone_cache is not None
    and pad_canvas is not None
    and pad_canvas.size == portrait_size
    and pad_canvas.mode == "RGB"
    and img.size == (1920, 462)
    and ph == 1920
    and 462 <= pw <= 494
  )
  if can_split:
    meta = (portrait_size, bool(rotate_180), id(pad_canvas))
    if zone_cache.get("_meta") != meta:
      zone_cache.clear()
      pad_canvas.paste((0, 0, 0), (0, 0, pw, ph))
      zone_cache["_meta"] = meta
    left_k, right_k = zone_keys
    y_left, y_mid, y_right = (1392, 528, 0) if rotate_180 else (0, 528, 1392)
    if zone_cache.get("left_key") != left_k:
      pad_canvas.paste(img.crop((0, 0, 528, 462)).transpose(transpose_op), (0, y_left))
      zone_cache["left_key"] = left_k
    if zone_cache.get("right_key") != right_k:
      pad_canvas.paste(img.crop((1392, 0, 1920, 462)).transpose(transpose_op), (0, y_right))
      zone_cache["right_key"] = right_k
    pad_canvas.paste(img.crop((528, 0, 1392, 462)).transpose(transpose_op), (0, y_mid))
    rotated = pad_canvas
  else:
    if zone_cache is not None:
      zone_cache.clear()
    rotated = img.transpose(transpose_op)
    if rotated.size != portrait_size:
      rw, rh = rotated.size
      if rh == ph and 0 < (pw - rw) <= 32:
        # Pad hidden bezel strip on the right (e.g. 462 -> 464) reusing caller canvas when available
        if pad_canvas is not None and pad_canvas.size == portrait_size and pad_canvas.mode == "RGB":
          padded = pad_canvas
        else:
          padded = Image.new("RGB", (pw, ph), (0, 0, 0))
        padded.paste(rotated, (0, 0))
        rotated = padded
      else:
        rotated = rotated.resize(portrait_size, Image.Resampling.LANCZOS)

  target = buf if buf is not None else BytesIO()
  q = max(30, min(95, int(quality)))
  sub = 0 if int(subsampling) == 0 else (1 if int(subsampling) == 1 else 2)
  attempts: list[tuple[int, int]] = []
  for cand in ((q, sub), (min(q, 76), sub), (min(q, 64), 2), (min(q, 54), 2)):
    if cand not in attempts:
      attempts.append(cand)

  tj = _get_turbojpeg()
  if tj is not None:
    try:
      from turbojpeg import TJPF_RGB, TJSAMP_420, TJSAMP_422, TJSAMP_444
      rgb_arr = np.asarray(rotated, dtype=np.uint8)
      samp_map = {0: TJSAMP_444, 1: TJSAMP_422, 2: TJSAMP_420}
      for try_q, try_sub in attempts:
        data = tj.encode(rgb_arr, quality=try_q, pixel_format=TJPF_RGB, jpeg_subsample=samp_map[try_sub])
        if max_bytes <= 0 or len(data) <= max_bytes or try_q <= 54:
          return data
    except Exception:
      pass

  for try_q, try_sub in attempts:
    target.seek(0)
    target.truncate(0)
    rotated.save(
      target,
      format="JPEG",
      quality=try_q,
      optimize=False,
      progressive=False,
      subsampling=try_sub,
    )
    data = target.getvalue()
    if max_bytes <= 0 or len(data) <= max_bytes or try_q <= 54:
      return data
  return target.getvalue()


def _resp_ok(resp: bytes | None) -> bool:
  if not resp:
    return False
  b1 = resp[1] if len(resp) > 1 else None
  b8 = resp[8] if len(resp) > 8 else None
  return (b1 == 0xC8) or (b8 == 0xC8)


def _extract_firmware_string(resp: bytes | None) -> str:
  if not resp or len(resp) <= 8:
    return ""
  raw = resp[8:48]
  chars: list[str] = []
  for b in raw:
    if b == 0:
      break
    if 32 <= b < 127:
      chars.append(chr(b))
    elif chars:
      break
  return "".join(chars).strip()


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
  """Lightweight libusb driver for TURZX 9.2 (0x1CBE:0x0092), 8.8 (0x0088), and 12.3 (0x0123)."""

  def __init__(self, expected_pid: int | None = None) -> None:
    self.expected_pid = expected_pid
    self._lock = threading.RLock()
    self._dev: Any = None
    self._pid: int | None = None
    self._ep_out: Any = None
    self._ep_in: Any = None
    self._brightness = 80
    self._fps = 15
    self._firmware = ""
    self._last_error = ""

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
  def firmware(self) -> str:
    return self._firmware

  @property
  def last_error(self) -> str:
    return self._last_error

  @property
  def portrait_size(self) -> tuple[int, int]:
    if self._pid in TURZX_PRODUCTS:
      _, pw, ph, _ = TURZX_PRODUCTS[self._pid]
      return (pw, ph)
    return (464, 1920)

  @property
  def landscape_size(self) -> tuple[int, int]:
    if self._pid in TURZX_PRODUCTS:
      _, _, ph, vis_w = TURZX_PRODUCTS[self._pid]
      return (ph, vis_w)
    return (1920, 462)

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
      except Exception as exc:
        self._last_error = f"pyusb import failed: {exc}"
        return False

      backend = self._find_backend()
      pids = [self.expected_pid] if self.expected_pid is not None else list(TURZX_PRODUCTS)
      found_dev = None
      found_pid: int | None = None
      for pid in pids:
        try:
          cand = usb_core.find(idVendor=TURZX_VENDOR_ID, idProduct=pid, backend=backend)
        except Exception as exc:
          self._last_error = f"USB scan error (0x{pid:04x}): {exc}"
          cand = None
        if cand is not None:
          found_dev = cand
          found_pid = pid
          break

      if found_dev is None or found_pid is None:
        self._last_error = ""
        return False

      step = "claim"
      try:
        if platform.system() == "Linux":
          try:
            if found_dev.is_kernel_driver_active(0):
              found_dev.detach_kernel_driver(0)
          except Exception:
            pass

        step = "set_configuration"
        try:
          found_dev.set_configuration()
        except Exception as exc:
          # On Linux, errno 16 (EBUSY) means the active configuration is already set
          if getattr(exc, "errno", None) != errno.EBUSY:
            raise

        step = "claim_interface"
        usb_util.claim_interface(found_dev, 0)

        step = "find_endpoints"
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
      except Exception as exc:
        self._last_error = f"USB {step} failed (0x{found_pid:04x}): {exc}"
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
      self._fps = 60 if int(fps) <= 0 else max(1, min(60, int(fps)))
      self._firmware = ""

      try:
        step = "drain"
        self._drain_in(attempts=16, timeout_ms=50)

        # 9.2" panels discard/echo the first command during their initial ~320ms boot window.
        # Retry SYNC until we receive an echo with 0xC8 acceptance.
        step = "sync"
        sync_resp: bytes | None = None
        for attempt in range(4):
          try:
            resp = self._command(CMD_SYNC, timeout_ms=1500)
            if _resp_ok(resp) or (self._ep_in is None):
              sync_resp = resp
              break
          except Exception:
            if attempt >= 3:
              raise
          self._drain_in(attempts=8, timeout_ms=50)
          time.sleep(0.25)

        if sync_resp is None and self._ep_in is not None:
          raise RuntimeError("TURZX SYNC handshake did not return 0xC8 ACK")
        self._firmware = _extract_firmware_string(sync_resp)

        # Stop built-in standby/wallpaper playback so base layer is free for JPEG frames
        step = "stop_playback"
        self._stop_playback(wait_s=1.0)

        # Clear upper PNG overlay layer with a fully transparent RGBA PNG
        step = "clear_overlay"
        self._clear_overlay()

        # Apply brightness (and optional FPS)
        step = "set_brightness"
        raw_bright = int(round(self._brightness / 100.0 * TURZX_BRIGHTNESS_MAX))
        self._command(CMD_BRIGHTNESS, {8: raw_bright}, timeout_ms=USB_COMMAND_TIMEOUT_MS)

        try:
          self._command(CMD_FPS, {8: self._fps}, timeout_ms=1000)
        except Exception:
          pass
      except Exception as exc:
        self._last_error = f"TURZX init ({step}) failed: {exc}"
        self._mark_disconnected()
        return False

      self._last_error = ""
      return True

  def _drain_in(self, attempts: int = 16, timeout_ms: int = 50) -> None:
    if self._ep_in is None:
      return
    for _ in range(attempts):
      try:
        self._ep_in.read(USB_IN_READ_SIZE, timeout_ms)
      except Exception:
        break

  def _command(
    self,
    cmd_id: int,
    fields: dict[int, int] | None = None,
    payload: bytes = b"",
    *,
    timeout_ms: int = USB_COMMAND_TIMEOUT_MS,
  ) -> bytes:
    if self._ep_out is None:
      raise RuntimeError("TURZX USB device is not open")
    pkt = build_command_header(cmd_id)
    if fields:
      for idx, val in fields.items():
        pkt[idx] = val & 0xFF
    wire = encrypt_command_packet(pkt) + payload if payload else encrypt_command_packet(pkt)
    self._ep_out.write(wire, timeout_ms)

    if self._ep_in is None:
      return b""

    target_id = cmd_id & 0xFF
    deadline = time.monotonic() + (timeout_ms / 1000.0)
    while True:
      remaining_ms = max(1, int((deadline - time.monotonic()) * 1000.0))
      raw = bytes(self._ep_in.read(USB_IN_READ_SIZE, remaining_ms))
      if raw and raw[0] == target_id:
        return raw
      if time.monotonic() >= deadline:
        raise TimeoutError(f"no echo reply for TURZX command {cmd_id}")

  def _stop_playback(self, wait_s: float = 1.0) -> None:
    self._command(CMD_STOP_PLAYBACK, timeout_ms=USB_COMMAND_TIMEOUT_MS)
    if self._ep_in is None:
      time.sleep(0.15)
      return
    deadline = time.monotonic() + max(0.2, wait_s)
    while time.monotonic() < deadline:
      resp = self._command(CMD_PLAYBACK_BUSY, timeout_ms=1000)
      if len(resp) <= 8 or resp[8] == 0:
        return
      time.sleep(0.1)

  def _clear_overlay(self) -> None:
    png_bytes = encode_transparent_overlay_png(self.portrait_size)
    resp = self._command(
      CMD_UPLOAD_PNG,
      _size_fields_be(len(png_bytes)),
      png_bytes,
      timeout_ms=USB_COMMAND_TIMEOUT_MS,
    )
    if self._ep_in is not None and not _resp_ok(resp):
      raise RuntimeError(f"TURZX rejected transparent overlay PNG ({len(png_bytes)} bytes)")

  def set_brightness(self, pct: int) -> None:
    val = max(0, min(100, int(pct)))
    with self._lock:
      self._brightness = val
      if not self.is_connected:
        return
      raw = int(round(val / 100.0 * TURZX_BRIGHTNESS_MAX))
      try:
        self._command(CMD_BRIGHTNESS, {8: raw}, timeout_ms=USB_COMMAND_TIMEOUT_MS)
      except Exception as exc:
        self._last_error = f"set_brightness failed: {exc}"
        if _exception_indicates_disconnect(exc):
          self._mark_disconnected()
        raise

  def set_fps(self, fps: int) -> None:
    val = 60 if int(fps) <= 0 else max(1, min(60, int(fps)))
    with self._lock:
      self._fps = val
      if not self.is_connected:
        return
      try:
        self._command(CMD_FPS, {8: val}, timeout_ms=USB_COMMAND_TIMEOUT_MS)
      except Exception as exc:
        self._last_error = f"set_fps failed: {exc}"
        if _exception_indicates_disconnect(exc):
          self._mark_disconnected()
        raise

  def send_jpeg(self, jpeg_bytes: bytes) -> None:
    with self._lock:
      if not self.is_connected:
        raise RuntimeError("TURZX USB device is not open")
      try:
        resp = self._command(
          CMD_UPLOAD_JPEG,
          _size_fields_be(len(jpeg_bytes)),
          jpeg_bytes,
          timeout_ms=USB_FRAME_TIMEOUT_MS,
        )
        if self._ep_in is not None and not _resp_ok(resp):
          raise RuntimeError(f"TURZX rejected JPEG frame ({len(jpeg_bytes)} bytes)")
      except Exception as exc:
        self._last_error = f"send_jpeg failed: {exc}"
        if _exception_indicates_disconnect(exc):
          self._mark_disconnected()
          raise RuntimeError("TURZX USB display disconnected") from exc
        raise

  def sleep_screen(self) -> None:
    with self._lock:
      if not self.is_connected:
        return
      try:
        self._command(CMD_BRIGHTNESS, {8: 0}, timeout_ms=1000)
      except Exception:
        pass

  def _mark_disconnected(self) -> None:
    dev = self._dev
    self._dev = None
    self._pid = None
    self._ep_out = None
    self._ep_in = None
    self._firmware = ""
    if dev is not None:
      try:
        _, usb_util = self._find_usb_core()
        try:
          usb_util.release_interface(dev, 0)
        except Exception:
          pass
        usb_util.dispose_resources(dev)
      except Exception:
        pass

  def close(self) -> None:
    with self._lock:
      if self._dev is not None:
        self.sleep_screen()
      self._mark_disconnected()
