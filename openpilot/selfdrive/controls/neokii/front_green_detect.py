"""Frozen v4 classical CV red-to-green traffic-light detector for Korean horizontal lamps.

Ported from kovapilot `front_green_detect.py` (uses AGNOS comma-deps-ffmpeg 7.1 via ctypes,
pure NumPy BT.601 YUV->RGB / 12-bit HSV / 8-way connected components; zero GPU/OpenCV/PyAV).
Uses RTLD_GLOBAL on libavutil and silences FFmpeg logs for clean AGNOS runtime behavior.
"""
from __future__ import annotations

import ctypes
import glob
import os

import numpy as np

BASE = {
  "PV_R": 150, "S_R": 100, "A_MIN": 2, "R_AS": 3.0, "EST_N": 20, "EST_FRAC": 0.6,
  "OFF_N": 6, "DY": 2.5, "DX0": 3.0, "DX1": 4.0, "PV_G": 170, "S_G": 120,
  "CONF_N": 6, "NEW_WIN": 40, "G_AS": 2.5, "HMIN_G": 70, "HMAX_G": 93, "Y_MAX": 150,
  "GAP_RESET": 10, "OVERLAP": 3, "ONSET_WIN": 10, "ALL_OFF": 0, "AO_W": 0.75,
  "GO_HOLD": 3.0, "PV_G_LOW": 170,
}
PRE = 1.0
Y1 = 175
RED = (10, 165, 60, 90)
YELLOW = (11, 34, 90, 120)
GREEN = (65, 96, 80, 100)
BLOB_MAX_AREA = 400
BLOB_MAX_SIDE = 24
WIDTH, HEIGHT = 526, 330

NONE, RED_SEEN, GO, BLINKER_HELD = 0, 1, 2, 3


def _round16(f: int) -> int:
  r = (f + (1 << 15)) >> 16
  return -0x8000 if r < -0x7FFF else (0x7FFF if r > 0x7FFF else r)


def _coefficients(inv_table=(104597, 132201, 25675, 53279)):
  crv, cbu, cgu, cgv = inv_table[0], inv_table[1], -inv_table[2], -inv_table[3]
  cy = ((1 << 16) * 255) // 219
  oy = 16 << 16
  cy = (cy * (1 << 16)) >> 16
  crv = (crv * (1 << 16) * (1 << 16)) >> 32
  cbu = (cbu * (1 << 16) * (1 << 16)) >> 32
  cgu = (cgu * (1 << 16) * (1 << 16)) >> 32
  cgv = (cgv * (1 << 16) * (1 << 16)) >> 32
  return (
    _round16(cy * (1 << 13)), _round16(crv * (1 << 13)), _round16(cbu * (1 << 13)),
    _round16(cgv * (1 << 13)), _round16(cgu * (1 << 13)), _round16(oy * (1 << 3)),
  )


Y_COEFF, VR_COEFF, UB_COEFF, VG_COEFF, UG_COEFF, Y_OFFSET = _coefficients()
UV_OFFSET = 0x400


def _sat16(a):
  return np.clip(a, -32768, 32767)


def yuv420_to_rgb24(y, u, v):
  h, w = y.shape
  Y = y.astype(np.int32)
  U = np.repeat(np.repeat(u.astype(np.int32), 2, axis=0), 2, axis=1)[:h, :w]
  V = np.repeat(np.repeat(v.astype(np.int32), 2, axis=0), 2, axis=1)[:h, :w]
  y8 = (((Y << 3) - Y_OFFSET + 32768) & 0xFFFF) - 32768
  u8 = _sat16((U << 3) - UV_OFFSET)
  v8 = _sat16((V << 3) - UV_OFFSET)
  yc = (y8 * Y_COEFF) >> 16
  g = _sat16(yc + _sat16(((u8 * UG_COEFF) >> 16) + ((v8 * VG_COEFF) >> 16)))
  b = _sat16(yc + ((u8 * UB_COEFF) >> 16))
  r = _sat16(yc + ((v8 * VR_COEFF) >> 16))
  return np.stack((np.clip(r, 0, 255), np.clip(g, 0, 255), np.clip(b, 0, 255)), axis=-1).astype(np.uint8)


_HSV_SHIFT = 12
_SDIV = np.array([0] + [int(round((255 << _HSV_SHIFT) / float(i))) for i in range(1, 256)], np.int64)
_HDIV180 = np.array([0] + [int(round((180 << _HSV_SHIFT) / (6.0 * i))) for i in range(1, 256)], np.int64)


def rgb_to_hsv(rgb):
  r = rgb[..., 0].astype(np.int64)
  g = rgb[..., 1].astype(np.int64)
  b = rgb[..., 2].astype(np.int64)
  v = np.maximum(np.maximum(b, g), r)
  vmin = np.minimum(np.minimum(b, g), r)
  diff = v - vmin
  s = (diff * _SDIV[v] + (1 << (_HSV_SHIFT - 1))) >> _HSV_SHIFT
  h = np.where(v == r, g - b, np.where(v == g, b - r + 2 * diff, r - g + 4 * diff))
  h = (h * _HDIV180[diff] + (1 << (_HSV_SHIFT - 1))) >> _HSV_SHIFT
  h = h + np.where(h < 0, 180, 0)
  return np.clip(h, 0, 255).astype(np.uint8), s.astype(np.uint8), v.astype(np.uint8)


def connected_components(mask):
  h, w = mask.shape
  pad = np.zeros((h, w + 2), np.int8)
  pad[:, 1:-1] = mask != 0
  d = np.diff(pad, axis=1)
  ry, rs = np.nonzero(d == 1)
  _, re = np.nonzero(d == -1)
  re = re - 1
  n_runs = len(ry)
  labels = np.zeros((h, w), np.int32)
  if n_runs == 0:
    return 1, labels, np.array([[0, 0, w, h, h * w]], np.int32), np.array([[(w - 1) / 2.0, (h - 1) / 2.0]], np.float64)
  parent = list(range(n_runs))

  def find(a):
    while parent[a] != a:
      parent[a] = parent[parent[a]]
      a = parent[a]
    return a

  row_start = np.searchsorted(ry, np.arange(h + 1)).tolist()
  rs_l, re_l = rs.tolist(), re.tolist()
  for yy in range(h - 1):
    a0, a1, b1 = row_start[yy], row_start[yy + 1], row_start[yy + 2]
    if a0 == a1 or a1 == b1:
      continue
    j = a1
    for i in range(a0, a1):
      while j < b1 and re_l[j] < rs_l[i] - 1:
        j += 1
      k = j
      while k < b1 and rs_l[k] <= re_l[i] + 1:
        ra, rb = find(i), find(k)
        if ra != rb:
          if ra < rb:
            parent[rb] = ra
          else:
            parent[ra] = rb
        k += 1
  roots = np.array([find(i) for i in range(n_runs)], np.int64)
  nbx = (w + 1) // 2
  key = (ry // 2) * nbx + rs // 2
  uniq, inv = np.unique(roots, return_inverse=True)
  comp_key = np.full(len(uniq), np.iinfo(np.int64).max, np.int64)
  np.minimum.at(comp_key, inv, key)
  order = np.argsort(comp_key, kind="stable")
  rank = np.empty(len(uniq), np.int64)
  rank[order] = np.arange(1, len(uniq) + 1)
  run_label = rank[inv]
  n = len(uniq) + 1
  length = re - rs + 1
  area = np.bincount(run_label, weights=length, minlength=n).astype(np.int64)
  sumx = np.bincount(run_label, weights=(rs + re) * length / 2.0, minlength=n)
  sumy = np.bincount(run_label, weights=ry * length, minlength=n)
  left = np.full(n, w, np.int64)
  right = np.full(n, -1, np.int64)
  top = np.full(n, h, np.int64)
  bottom = np.full(n, -1, np.int64)
  np.minimum.at(left, run_label, rs)
  np.maximum.at(right, run_label, re)
  np.minimum.at(top, run_label, ry)
  np.maximum.at(bottom, run_label, ry)
  stats = np.zeros((n, 5), np.int32)
  stats[1:, 0] = left[1:]
  stats[1:, 1] = top[1:]
  stats[1:, 2] = right[1:] - left[1:] + 1
  stats[1:, 3] = bottom[1:] - top[1:] + 1
  stats[1:, 4] = area[1:]
  fg = int(area[1:].sum())
  stats[0] = (0, 0, w, h, h * w - fg)
  cen = np.zeros((n, 2), np.float64)
  cen[1:, 0] = sumx[1:] / area[1:]
  cen[1:, 1] = sumy[1:] / area[1:]
  ally = np.arange(h, dtype=np.float64)
  allx = np.arange(w, dtype=np.float64)
  bg = h * w - fg
  if bg > 0:
    cen[0, 0] = (allx.sum() * h - sumx[1:].sum()) / bg
    cen[0, 1] = (ally.sum() * w - sumy[1:].sum()) / bg
  for i in range(n_runs):
    labels[ry[i], rs_l[i]:re_l[i] + 1] = run_label[i]
  return n, labels, stats, cen


def _blobs(mask, col, H, S, V, fi, out):
  n, lab, st, cen = connected_components(mask)
  h_, w_ = mask.shape
  for k in range(1, n):
    x, y, w, h, a = (int(v) for v in st[k])
    if a > BLOB_MAX_AREA or w > BLOB_MAX_SIDE or h > BLOB_MAX_SIDE:
      continue
    x0, y0, x1, y1 = max(0, x - 1), max(0, y - 1), min(w_, x + w + 1), min(h_, y + h + 1)
    sel = lab[y:y + h, x:x + w] == k
    hh, ss, vv = H[y:y + h, x:x + w][sel], S[y:y + h, x:x + w][sel], V[y:y + h, x:x + w][sel]
    peak = int(V[y0:y1, x0:x1].max())
    rx0, ry0, rx1, ry1 = max(0, x - 3), max(0, y - 2), min(w_, x + w + 3), min(h_, y + h + 2)
    ring = V[ry0:ry1, rx0:rx1].astype(np.int16)
    m = np.ones(ring.shape, bool)
    m[y0 - ry0:y1 - ry0, x0 - rx0:x1 - rx0] = False
    rv = ring[m]
    rmed = int(np.median(rv)) if rv.size else 0
    dark = float(np.mean(rv < 90)) if rv.size else 0.0
    if col == 0:
      mh = float(np.mean(np.where(hh > 90, hh.astype(float) - 180.0, hh)))
    else:
      mh = float(np.mean(hh))
    out.append((fi, col, cen[k][0], cen[k][1], a, w, h, mh, float(np.mean(ss)), float(np.max(ss)), float(np.mean(vv)), peak, rmed, dark))


def candidates(rgb_top, fi: int = 0):
  H, S, V = rgb_to_hsv(rgb_top[:Y1])
  red = (((H <= RED[0]) | (H >= RED[1])) & (S >= RED[2]) & (V >= RED[3])).astype(np.uint8)
  yel = ((H >= YELLOW[0]) & (H <= YELLOW[1]) & (S >= YELLOW[2]) & (V >= YELLOW[3])).astype(np.uint8)
  grn = ((H >= GREEN[0]) & (H <= GREEN[1]) & (S >= GREEN[2]) & (V >= GREEN[3])).astype(np.uint8)
  out = []
  _blobs(red, 0, H, S, V, fi, out)
  _blobs(yel, 1, H, S, V, fi, out)
  _blobs(grn, 2, H, S, V, fi, out)
  return np.array(out, dtype=np.float64).reshape(-1, 14)


_FRAME_DATA, _FRAME_LINESIZE, _FRAME_WIDTH, _FRAME_HEIGHT, _FRAME_FORMAT = 0, 64, 104, 108, 116
_PACKET_DATA = 24
_YUV420P = 0
_AV_LOG_QUIET = -8


def _lib_dir() -> str:
  import ffmpeg
  return ffmpeg.LIB_DIR


class H264Decoder:
  def __init__(self, lib_dir: str | None = None, rows: int = Y1):
    d = lib_dir or _lib_dir()
    avutil_path = sorted(glob.glob(os.path.join(d, "libavutil.so.*")))[0]
    avcodec_path = sorted(glob.glob(os.path.join(d, "libavcodec.so.*")))[0]
    self.avutil = ctypes.CDLL(avutil_path, mode=ctypes.RTLD_GLOBAL)
    self.avcodec = ctypes.CDLL(avcodec_path, mode=ctypes.RTLD_GLOBAL)
    c, u = self.avcodec, self.avutil
    try:
      u.av_log_set_level.argtypes = [ctypes.c_int]
      u.av_log_set_level(_AV_LOG_QUIET)
    except Exception:
      pass
    c.avcodec_find_decoder_by_name.restype = ctypes.c_void_p
    c.avcodec_find_decoder_by_name.argtypes = [ctypes.c_char_p]
    c.avcodec_alloc_context3.restype = ctypes.c_void_p
    c.avcodec_alloc_context3.argtypes = [ctypes.c_void_p]
    c.avcodec_open2.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p]
    c.avcodec_free_context.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
    c.av_packet_alloc.restype = ctypes.c_void_p
    c.av_new_packet.argtypes = [ctypes.c_void_p, ctypes.c_int]
    c.av_packet_unref.argtypes = [ctypes.c_void_p]
    c.av_packet_free.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
    c.avcodec_send_packet.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    c.avcodec_receive_frame.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    u.av_frame_alloc.restype = ctypes.c_void_p
    u.av_frame_unref.argtypes = [ctypes.c_void_p]
    u.av_frame_free.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
    u.av_opt_set.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int]
    self.rows = rows
    self.codec = c.avcodec_find_decoder_by_name(b"h264")
    if not self.codec:
      raise RuntimeError("no h264 decoder")
    self.ctx = None
    self.pkt = ctypes.c_void_p(c.av_packet_alloc())
    self.frame = ctypes.c_void_p(u.av_frame_alloc())
    if not self.pkt.value or not self.frame.value:
      self.close()
      raise RuntimeError("av_alloc")
    try:
      self.reset()
    except Exception:
      self.close()
      raise

  def __del__(self) -> None:
    try:
      self.close()
    except Exception:
      pass

  def reset(self) -> None:
    c = self.avcodec
    if self.ctx is not None:
      c.avcodec_free_context(ctypes.byref(self.ctx))
      self.ctx = None
    ctx = ctypes.c_void_p(c.avcodec_alloc_context3(self.codec))
    if not ctx.value:
      raise RuntimeError("avcodec_alloc_context3")
    self.avutil.av_opt_set(ctx, b"threads", b"1", 0)
    self.avutil.av_opt_set(ctx, b"flags", b"+low_delay", 0)
    if c.avcodec_open2(ctx, self.codec, None) < 0:
      c.avcodec_free_context(ctypes.byref(ctx))
      raise RuntimeError("avcodec_open2")
    self.ctx = ctx

  def close(self) -> None:
    c, u = self.avcodec, self.avutil
    if getattr(self, "ctx", None) is not None and self.ctx.value:
      c.avcodec_free_context(ctypes.byref(self.ctx))
      self.ctx = None
    if getattr(self, "pkt", None) is not None and self.pkt.value:
      c.av_packet_free(ctypes.byref(self.pkt))
    if getattr(self, "frame", None) is not None and self.frame.value:
      u.av_frame_free(ctypes.byref(self.frame))

  def decode(self, data: bytes):
    c, u = self.avcodec, self.avutil
    if not self.ctx or not self.ctx.value or not self.pkt.value or not self.frame.value:
      return None
    if not data or c.av_new_packet(self.pkt, len(data)) < 0:
      return None
    try:
      ptr = ctypes.c_void_p.from_address(self.pkt.value + _PACKET_DATA).value
      if not ptr:
        return None
      ctypes.memmove(ptr, data, len(data))
      ret = c.avcodec_send_packet(self.ctx, self.pkt)
    finally:
      c.av_packet_unref(self.pkt)
    if ret < 0:
      return None
    got = None
    while True:
      ret = c.avcodec_receive_frame(self.ctx, self.frame)
      if ret < 0:
        break
      try:
        got = self._planes()
      finally:
        u.av_frame_unref(self.frame)
    return got

  def _planes(self):
    base = self.frame.value
    width = ctypes.c_int.from_address(base + _FRAME_WIDTH).value
    height = ctypes.c_int.from_address(base + _FRAME_HEIGHT).value
    fmt = ctypes.c_int.from_address(base + _FRAME_FORMAT).value
    if width != WIDTH or height != HEIGHT or fmt != _YUV420P:
      return None
    rows, crow, cw = self.rows, (self.rows + 1) // 2, (WIDTH + 1) // 2
    out = []
    for i, (n, w) in enumerate(((rows, WIDTH), (crow, cw), (crow, cw))):
      ptr = ctypes.c_void_p.from_address(base + _FRAME_DATA + 8 * i).value
      ls = ctypes.c_int.from_address(base + _FRAME_LINESIZE + 4 * i).value
      if not ptr or ls < w or ls <= 0:
        return None
      buf = np.frombuffer(ctypes.string_at(ptr, ls * n), np.uint8).reshape(n, ls)[:, :w]
      out.append(buf.copy())
    return tuple(out)


class _Track:
  __slots__ = ("est", "first", "id", "last", "n", "off", "on_hist", "w", "ws", "x", "y")

  def __init__(self, x, y, w, f, tid):
    self.x, self.y, self.w = x, y, w
    self.n, self.first, self.last = 1, f, f
    self.est = False
    self.off = 0
    self.on_hist = [f]
    self.ws = [w]
    self.id = tid


class GreenStart:
  def __init__(self, P=None):
    self.P = dict(BASE if P is None else P)
    self.f = -1
    self.tracks = []
    self.greens_hist = []
    self.go_on = None
    self.go_on_t = None
    self.events = []
    self.red_run = 0
    self.cand_link = {}
    self.gap = 0
    self.next_id = 0
    self.state = NONE

  def established(self) -> int:
    return sum(1 for T in self.tracks if T.est)

  def step(self, t: float, seen: bool, c) -> int:
    P = self.P
    self.f += 1
    f = self.f
    if self.go_on is not None and t - self.go_on_t >= P["GO_HOLD"] - 1e-6:
      self.events[-1][1], self.events[-1][2] = t, "3s"
      self.go_on = self.go_on_t = None
      self.tracks, self.greens_hist, self.cand_link = [], [], {}
    if not seen:
      self.gap += 1
      if self.gap > P["GAP_RESET"]:
        self.tracks = []
        self.greens_hist = []
      self.cand_link = {}
      self.state = NONE if self.go_on is None else GO
      return self.state
    self.gap = 0
    cc = c[c[:, 3] <= P["Y_MAX"]] if len(c) else np.zeros((0, 14))
    reds = cc[(cc[:, 1] == 0) & (cc[:, 11] >= P["PV_R"]) & (cc[:, 9] >= P["S_R"]) & (cc[:, 4] >= P["A_MIN"])]
    warm = cc[(cc[:, 1] == 1) & (cc[:, 11] >= P["PV_R"]) & (cc[:, 4] >= P["A_MIN"])]
    grn = cc[
      (cc[:, 1] == 2) & (cc[:, 11] >= P["PV_G_LOW"]) & (cc[:, 9] >= P["S_G"])
      & (cc[:, 4] >= P["A_MIN"]) & (cc[:, 7] >= P["HMIN_G"]) & (cc[:, 7] <= P["HMAX_G"])
    ]
    tracks = self.tracks
    used = set()
    on_now = set()
    for T in tracks:
      best, bd = -1, 1e9
      for j in range(len(reds)):
        d = abs(reds[j, 2] - T.x) + abs(reds[j, 3] - T.y)
        if d < bd and abs(reds[j, 2] - T.x) <= P["R_AS"] and abs(reds[j, 3] - T.y) <= P["R_AS"]:
          best, bd = j, d
      hit = best >= 0
      if hit:
        used.add(best)
        T.x += 0.2 * (reds[best, 2] - T.x)
        T.y += 0.2 * (reds[best, 3] - T.y)
        T.ws.append(reds[best, 5])
      else:
        for j in range(len(warm)):
          if abs(warm[j, 2] - T.x) <= P["R_AS"] - 1.0 and abs(warm[j, 3] - T.y) <= P["R_AS"] - 1.0:
            hit = True
            break
      if hit:
        T.n += 1
        T.last = f
        T.off = 0
        T.on_hist.append(f)
        on_now.add(T.id)
        life = (f - T.first) // P.get("STEP", 1) + 1
        if not T.est and T.n >= P["EST_N"] and T.n / life >= P["EST_FRAC"]:
          T.est = True
          T.w = float(np.median(T.ws))
      else:
        T.off += 1
    for j in range(len(reds)):
      if j not in used:
        if any(abs(reds[j, 2] - T.x) <= P["R_AS"] and abs(reds[j, 3] - T.y) <= P["R_AS"] for T in tracks):
          continue
        tracks.append(_Track(reds[j, 2], reds[j, 3], reds[j, 5], f, self.next_id))
        self.next_id += 1
    tracks = [T for T in tracks if T.est or (f - T.last) < 40]
    keep = []
    for T in sorted(tracks, key=lambda T: -T.n):
      dup = None
      for K in keep:
        if abs(K.x - T.x) <= 1.5 and abs(K.y - T.y) <= 1.5:
          dup = K
          break
      if dup is None:
        keep.append(T)
      else:
        dup.est = dup.est or T.est
        if T.id in on_now:
          on_now.add(dup.id)
          dup.off = 0
          dup.last = max(dup.last, T.last)
    tracks = keep
    self.tracks = tracks
    for g in grn:
      self.greens_hist.append((f, g[2], g[3]))
    keep_from = f - (P["NEW_WIN"] + P["ONSET_WIN"] + 2 * P["CONF_N"] + 10)
    if self.greens_hist and self.greens_hist[0][0] < keep_from:
      self.greens_hist = [h for h in self.greens_hist if h[0] >= keep_from]
    any_red_on = any(T.est and T.id in on_now for T in tracks)
    self.state = RED_SEEN if any_red_on else NONE
    if self.go_on is not None:
      gi = self.events[-1][3]
      tg = [T for T in tracks if T.id == gi["track"]] or [
        T for T in tracks if T.est and abs(T.x - gi["rx"]) <= P["R_AS"] and abs(T.y - gi["ry"]) <= P["R_AS"]
      ]
      self.red_run = self.red_run + 1 if any(T.id in on_now for T in tg) else 0
      if self.red_run >= P["CONF_N"]:
        self.events[-1][1], self.events[-1][2] = t, "red"
        self.go_on = self.go_on_t = None
        self.tracks, self.greens_hist, self.cand_link = [], [], {}
      else:
        self.state = GO
      return self.state
    new_link = {}
    new_go = None
    cand_link = self.cand_link
    for T in tracks:
      i = T.id
      if not T.est or T.off < 1:
        continue
      if T.off > P["ONSET_WIN"] and not any(k[0] == i for k in cand_link):
        continue
      sc = max(T.w, 2.0)
      for g in grn:
        dx, dy = g[2] - T.x, g[3] - T.y
        if abs(dy) > P["DY"] or dx < P["DX0"] or dx > P["DX1"] * sc + 2.0:
          continue
        lo, hi = T.last - P["NEW_WIN"], T.last - P["OVERLAP"]
        old = any(lo <= hf <= hi and abs(hx - g[2]) <= P["G_AS"] and abs(hy - g[3]) <= P["G_AS"] for hf, hx, hy in self.greens_hist)
        if old:
          continue
        k = None
        for (ti, gx, gy) in cand_link:
          if ti == i and abs(gx - g[2]) <= P["G_AS"] and abs(gy - g[3]) <= P["G_AS"]:
            k = (ti, gx, gy)
            break
        if k:
          cnt, first_off = cand_link[k][0] + 1, cand_link[k][1]
        else:
          cnt, first_off = 1, T.off
        prev = new_link.get((i, g[2], g[3]))
        if prev is None or prev[0] < cnt:
          new_link[(i, g[2], g[3])] = (cnt, first_off)
        if cnt >= P["CONF_N"] and T.off >= P["OFF_N"] and first_off <= P["ONSET_WIN"]:
          if P["ALL_OFF"]:
            if any(K.est and K.id in on_now and K.id != T.id and K.w >= P["AO_W"] * T.w for K in tracks):
              continue
          new_go = {
            "track": i, "rx": round(T.x, 1), "ry": round(T.y, 1), "rw": round(T.w, 1),
            "gx": round(float(g[2]), 1), "gy": round(float(g[3]), 1), "off": T.off, "first_off": first_off,
          }
    self.cand_link = new_link
    if new_go is not None:
      self.go_on, self.go_on_t, self.red_run = f, t, 0
      self.events.append([t, None, None, new_go])
      self.state = GO
    return self.state

  def end(self) -> None:
    if self.go_on is not None:
      self.events[-1][2] = "end"


class BlinkerGate:
  def __init__(self, pre: float = PRE):
    self.pre = pre
    self.records = []
    self.event = None
    self.held = False

  def record(self, t: float, left: bool, right: bool) -> None:
    if self.records and t < self.records[-1][0]:
      return
    self.records.append((t, bool(left), bool(right)))
    if len(self.records) > 2000:
      self.records = self.records[-1000:]

  def _on_in(self, a: float, b: float) -> bool:
    for t, left, right in reversed(self.records):
      if t > b:
        continue
      if t <= a:
        return left or right
      if left or right:
        return True
    return False

  def step(self, t: float, state: int, event) -> bool:
    if state != GO or event is None:
      self.event, self.held = None, False
      return False
    if event is not self.event:
      self.event, self.held = event, False
    if not self.held and self._on_in(event[0] - self.pre, t):
      self.held = True
    return not self.held
