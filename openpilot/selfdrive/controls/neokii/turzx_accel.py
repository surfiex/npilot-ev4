"""Optional native C/NEON accelerator for TURZX Camera AR NV12 -> RGB conversion.

Automatically compiles a tiny self-contained C99 shared library once using the system
`clang` / `gcc` (`-O3 -mcpu=native` on ARM64 comma 4) and caches it by content hash.
Falls back transparently to None (NumPy path) on Windows or any host without a C compiler.
"""
from __future__ import annotations

import ctypes
import hashlib
import os
import platform
import shutil
import subprocess
import sys
import threading
from typing import Any

from PIL import Image

try:
  import numpy as np
except Exception:
  np = None  # type: ignore[assignment]

_C_SOURCE = r"""
#include <stdint.h>

static int32_t Y_LUT[256];
static int32_t RV_LUT[256];
static int32_t GU_LUT[256];
static int32_t GV_LUT[256];
static int32_t BU_LUT[256];
static uint8_t CLAMP_LUT[1024];
static int _LUTS_INIT = 0;

static void init_luts(void) {
  if (_LUTS_INIT) return;
  for (int i = 0; i < 256; ++i) {
    int32_t ys = i - 16;
    int32_t cs = i - 128;
    Y_LUT[i]  = 298 * ys + 128;
    RV_LUT[i] = 409 * cs;
    GU_LUT[i] = -100 * cs;
    GV_LUT[i] = -208 * cs;
    BU_LUT[i] = 516 * cs;
  }
  for (int i = 0; i < 1024; ++i) {
    int v = i - 384;
    if (v < 0) v = 0;
    else if (v > 255) v = 255;
    CLAMP_LUT[i] = (uint8_t)v;
  }
  _LUTS_INIT = 1;
}

/* Single-pass branchless LUT BT.601 limited-range NV12 crop+scale -> packed RGB24.
 * Supports arbitrary row strides and element steps (e.g. interleaved UV step=2) with zero copies.
 */
void nv12_crop_scale_bt601_rgb(
    const uint8_t * __restrict y_ptr, int32_t y_stride,
    const uint8_t * __restrict u_ptr, int32_t u_stride, int32_t u_step,
    const uint8_t * __restrict v_ptr, int32_t v_stride, int32_t v_step,
    int32_t src_w, int32_t src_h, int32_t uv_w, int32_t uv_h,
    int32_t cy0, int32_t out_w, int32_t out_h,
    uint8_t * __restrict out_rgb) {
  if (out_w <= 0 || out_h <= 0 || out_w > 2048 || src_w <= 0 || src_h <= 0 || uv_w <= 0 || uv_h <= 0) {
    return;
  }
  init_luts();

  const int32_t max_x = src_w - 1;
  const int32_t max_ux = uv_w - 1;
  const uint32_t denom_x = (uint32_t)((out_w > 1) ? (out_w - 1) : 1);
  const uint32_t dx_fp = (uint32_t)((((uint64_t)(uint32_t)max_x) << 16) / denom_x);

  const int32_t max_y = src_h - 1;
  const int32_t span_y = (max_y > cy0) ? (max_y - cy0) : 0;
  const int32_t max_uy = uv_h - 1;
  const int32_t denom_y = (out_h > 1) ? (out_h - 1) : 1;
  const int fast_nv12 = (u_step == 2 && v_step == 2);

  for (int32_t oy = 0; oy < out_h; ++oy) {
    int32_t sy = cy0 + (int32_t)(((int64_t)oy * span_y + (denom_y / 2)) / denom_y);
    if (sy < 0) sy = 0;
    else if (sy > max_y) sy = max_y;
    int32_t uy = sy >> 1;
    if (uy > max_uy) uy = max_uy;

    const uint8_t * __restrict y_row = y_ptr + (int64_t)sy * y_stride;
    const uint8_t * __restrict u_row = u_ptr + (int64_t)uy * u_stride;
    const uint8_t * __restrict v_row = v_ptr + (int64_t)uy * v_stride;
    uint8_t * __restrict dst = out_rgb + (int64_t)oy * out_w * 3;
    uint32_t fx = 32768u;

    if (fast_nv12) {
      for (int32_t ox = 0; ox < out_w; ++ox) {
        int32_t sx = (int32_t)(fx >> 16);
        if (sx > max_x) sx = max_x;
        int32_t ux = sx >> 1;
        if (ux > max_ux) ux = max_ux;
        int32_t uo = ux << 1;
        int32_t yv = Y_LUT[y_row[sx]];
        uint8_t ub = u_row[uo];
        uint8_t vb = v_row[uo];
        dst[0] = CLAMP_LUT[((yv + RV_LUT[vb]) >> 8) + 384];
        dst[1] = CLAMP_LUT[((yv + GU_LUT[ub] + GV_LUT[vb]) >> 8) + 384];
        dst[2] = CLAMP_LUT[((yv + BU_LUT[ub]) >> 8) + 384];
        dst += 3;
        fx += dx_fp;
      }
    } else {
      for (int32_t ox = 0; ox < out_w; ++ox) {
        int32_t sx = (int32_t)(fx >> 16);
        if (sx > max_x) sx = max_x;
        int32_t ux = sx >> 1;
        if (ux > max_ux) ux = max_ux;
        int32_t yv = Y_LUT[y_row[sx]];
        uint8_t ub = u_row[ux * u_step];
        uint8_t vb = v_row[ux * v_step];
        dst[0] = CLAMP_LUT[((yv + RV_LUT[vb]) >> 8) + 384];
        dst[1] = CLAMP_LUT[((yv + GU_LUT[ub] + GV_LUT[vb]) >> 8) + 384];
        dst[2] = CLAMP_LUT[((yv + BU_LUT[ub]) >> 8) + 384];
        dst += 3;
        fx += dx_fp;
      }
    }
  }
}
"""

_LOAD_LOCK = threading.Lock()
_LIB_LOADED = False
_LIB: ctypes.CDLL | None = None


def _find_compiler() -> str | None:
  for cand in ("/usr/local/bin/clang", "clang", "gcc"):
    found = cand if (os.path.isabs(cand) and os.access(cand, os.X_OK)) else shutil.which(cand)
    if found:
      return found
  return None


def _cache_dir() -> str:
  for cand in ("/data/tmp", "/tmp"):
    if os.path.isdir(cand) and os.access(cand, os.W_OK):
      return cand
  return "/tmp"


def get_native_lib() -> ctypes.CDLL | None:
  global _LIB_LOADED, _LIB
  if _LIB_LOADED:
    return _LIB
  with _LOAD_LOCK:
    if _LIB_LOADED:
      return _LIB
    _LIB_LOADED = True
    if sys.platform != "linux" or np is None:
      return None
    src_hash = hashlib.sha256(_C_SOURCE.encode("utf-8")).hexdigest()[:12]
    arch = platform.machine() or "linux"
    cdir = _cache_dir()
    so_path = os.path.join(cdir, f"libturzx_nv12_{arch}_{src_hash}.so")
    if not os.path.isfile(so_path):
      cc = _find_compiler()
      if not cc:
        return None
      c_path = f"{so_path}.{os.getpid()}.c"
      tmp_so = f"{so_path}.{os.getpid()}.tmp.so"
      try:
        with open(c_path, "w", encoding="utf-8") as f:
          f.write(_C_SOURCE)
        flags = ["-O3", "-shared", "-fPIC"]
        if arch in ("aarch64", "arm64"):
          flags.append("-mcpu=native")
        else:
          flags.append("-march=native")
        proc = subprocess.run(
          [cc, *flags, c_path, "-o", tmp_so],
          stdout=subprocess.DEVNULL,
          stderr=subprocess.DEVNULL,
          timeout=20,
          check=False,
        )
        if proc.returncode != 0 or not os.path.isfile(tmp_so):
          return None
        os.replace(tmp_so, so_path)
      except Exception:
        return None
      finally:
        for p in (c_path, tmp_so):
          try:
            if os.path.exists(p):
              os.unlink(p)
          except OSError:
            pass
    try:
      lib = ctypes.CDLL(so_path)
      fn = lib.nv12_crop_scale_bt601_rgb
      u8p = ctypes.POINTER(ctypes.c_uint8)
      i32 = ctypes.c_int32
      fn.argtypes = [
        u8p, i32,
        u8p, i32, i32,
        u8p, i32, i32,
        i32, i32, i32, i32,
        i32, i32, i32,
        u8p,
      ]
      fn.restype = None
      _LIB = lib
    except Exception:
      _LIB = None
    return _LIB


def nv12_planes_to_rgb_native(
  y_plane: Any,
  u_plane: Any,
  v_plane: Any,
  *,
  out_w: int,
  out_h: int,
  cy0: int,
) -> Image.Image | None:
  """Zero-copy native C/NEON NV12 crop+scale -> RGB24 Image. Returns None if unavailable."""
  lib = get_native_lib()
  if lib is None or np is None:
    return None
  if out_w <= 0 or out_h <= 0 or out_w > 2048:
    return None
  try:
    y_arr = np.asarray(y_plane, dtype=np.uint8)
    u_arr = np.asarray(u_plane, dtype=np.uint8)
    v_arr = np.asarray(v_plane, dtype=np.uint8)
    if y_arr.ndim != 2 or u_arr.ndim != 2 or v_arr.ndim != 2:
      return None
    # Native kernel requires contiguous Y pixels (step=1); UV allows arbitrary horizontal step (e.g. step=2)
    if y_arr.strides[1] != 1:
      y_arr = np.ascontiguousarray(y_arr)
    if u_arr.strides[1] <= 0:
      u_arr = np.ascontiguousarray(u_arr)
    if v_arr.strides[1] <= 0:
      v_arr = np.ascontiguousarray(v_arr)
    src_h, src_w = int(y_arr.shape[0]), int(y_arr.shape[1])
    uv_h, uv_w = int(u_arr.shape[0]), int(u_arr.shape[1])
    if src_h <= 0 or src_w <= 0 or uv_h <= 0 or uv_w <= 0:
      return None
    out_arr = np.empty((out_h, out_w, 3), dtype=np.uint8)
    u8p = ctypes.POINTER(ctypes.c_uint8)
    lib.nv12_crop_scale_bt601_rgb(
      y_arr.ctypes.data_as(u8p), int(y_arr.strides[0]),
      u_arr.ctypes.data_as(u8p), int(u_arr.strides[0]), int(u_arr.strides[1]),
      v_arr.ctypes.data_as(u8p), int(v_arr.strides[0]), int(v_arr.strides[1]),
      src_w, src_h, uv_w, uv_h,
      int(cy0), int(out_w), int(out_h),
      out_arr.ctypes.data_as(u8p),
    )
    return Image.fromarray(out_arr, mode="RGB")
  except Exception:
    return None
