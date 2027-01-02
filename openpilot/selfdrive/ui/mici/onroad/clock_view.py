"""Burn-in-safe KST OLED Clock overlay for comma 4 (mici) onroad clock mode.

Ported from kovapilot `display/screen_mode.py` + `mici/onroad/clock_view.py`.
Shifts position by >= 24 px every 10 minutes to protect the OLED panel while skipping camera rendering.
"""
from __future__ import annotations

import math
import random
import time

import raylib_nb as rl

from openpilot.common.time_helpers import system_time_valid
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

TIME_FONT_SIZE = 74
DATE_FONT_SIZE = 34
LINE_GAP = 4
MARGIN_PX = 16
BOTTOM_CLEAR = 36
RIGHT_CLEAR = 25
REPLACE_INTERVAL_S = 600.0  # 10 min burn-in shift
MIN_SHIFT_PX = 24.0
REPLACE_TRIES = 12

WEEKDAYS = ("MON", "TUE", "WED", "THU", "FRI", "SAT", "SUN")
TIME_COLOR = rl.Color(225, 225, 228, 255)
DATE_COLOR = rl.Color(150, 156, 168, 255)


def kst_strings(wall_s: float | None = None) -> tuple[str, str]:
  if not system_time_valid():
    return "--:--:--", ""
  now = time.time() if wall_s is None else float(wall_s)
  tm = time.gmtime(now + 9 * 3600)  # KST UTC+9, immune to missing tzdata
  t_str = f"{tm.tm_hour:02d}:{tm.tm_min:02d}:{tm.tm_sec:02d}"
  d_str = f"{tm.tm_year:04d}.{tm.tm_mon:02d}.{tm.tm_mday:02d} {WEEKDAYS[tm.tm_wday]}"
  return t_str, d_str


class ClockView:
  def __init__(self) -> None:
    self._font_time = gui_app.font(FontWeight.DISPLAY)
    self._font_date = gui_app.font(FontWeight.ROMAN)
    self._rng = random.Random()
    self._pos: tuple[float, float] | None = None
    self._last_move_mono: float = 0.0
    self._last_seen_mono: float = 0.0

  @staticmethod
  def _bounds(rect: rl.Rectangle, bw: float, bh: float) -> tuple[float, float, float, float]:
    x0 = rect.x + MARGIN_PX
    y0 = rect.y + MARGIN_PX
    x1 = max(x0, rect.x + rect.width - RIGHT_CLEAR - bw)
    y1 = max(y0, rect.y + rect.height - BOTTOM_CLEAR - bh)
    return x0, y0, x1, y1

  def _pick_position(self, rect: rl.Rectangle, bw: float, bh: float, avoid: tuple[float, float] | None) -> tuple[float, float]:
    x0, y0, x1, y1 = self._bounds(rect, bw, bh)
    if avoid is None:
      return self._rng.uniform(x0, x1), self._rng.uniform(y0, y1)
    best = (0.5 * (x0 + x1), 0.5 * (y0 + y1))
    best_d = math.hypot(best[0] - avoid[0], best[1] - avoid[1])
    for _ in range(REPLACE_TRIES):
      cx = self._rng.uniform(x0, x1)
      cy = self._rng.uniform(y0, y1)
      d = math.hypot(cx - avoid[0], cy - avoid[1])
      if d >= MIN_SHIFT_PX:
        return cx, cy
      if d > best_d:
        best_d = d
        best = (cx, cy)
    for cx, cy in ((x0, y0), (x1, y0), (x0, y1), (x1, y1)):
      d = math.hypot(cx - avoid[0], cy - avoid[1])
      if d > best_d:
        best_d = d
        best = (cx, cy)
    return best

  def _measure_scaled(self, rect: rl.Rectangle, t_str: str, d_str: str):
    t_sz = TIME_FONT_SIZE
    d_sz = DATE_FONT_SIZE
    ts = measure_text_cached(self._font_time, t_str, t_sz)
    ref_ts = measure_text_cached(self._font_time, "00:00:00", t_sz)
    ds = measure_text_cached(self._font_date, d_str, d_sz) if d_str else None
    bw = max(ts.x, ref_ts.x, ds.x if ds is not None else 0.0)
    max_w = max(1.0, rect.width - MARGIN_PX - RIGHT_CLEAR)
    if bw > max_w:
      scale = max(0.35, max_w / bw)
      t_sz = max(12, int(TIME_FONT_SIZE * scale))
      d_sz = max(10, int(DATE_FONT_SIZE * scale))
      ts = measure_text_cached(self._font_time, t_str, t_sz)
      ref_ts = measure_text_cached(self._font_time, "00:00:00", t_sz)
      ds = measure_text_cached(self._font_date, d_str, d_sz) if d_str else None
      bw = max(ts.x, ref_ts.x, ds.x if ds is not None else 0.0)
    bh = (max(ts.y, ref_ts.y) + LINE_GAP + ds.y) if ds is not None else max(ts.y, ref_ts.y)
    return bw, bh, t_sz, d_sz, ts, ds

  def render(self, rect: rl.Rectangle, hide: bool = False) -> None:
    now = time.monotonic()
    reappeared = (now - self._last_seen_mono) > 0.5
    self._last_seen_mono = now
    t_str, d_str = kst_strings()
    bw, bh, t_sz, d_sz, ts, ds = self._measure_scaled(rect, t_str, d_str)
    x0, y0, x1, y1 = self._bounds(rect, bw, bh)
    out_of_bounds = (
      self._pos is None
      or self._pos[0] < x0 or self._pos[0] > x1
      or self._pos[1] < y0 or self._pos[1] > y1
    )
    if self._pos is None or reappeared or out_of_bounds:
      self._pos = self._pick_position(rect, bw, bh, None if self._pos is None else self._pos)
      self._last_move_mono = now
    elif (now - self._last_move_mono) >= REPLACE_INTERVAL_S:
      self._pos = self._pick_position(rect, bw, bh, self._pos)
      self._last_move_mono = now

    if hide:
      return

    x, y = self._pos
    rl.draw_text_ex(self._font_time, t_str, rl.Vector2(round(x + (bw - ts.x) * 0.5), round(y)), t_sz, 0, TIME_COLOR)
    if ds is not None:
      rl.draw_text_ex(
        self._font_date, d_str,
        rl.Vector2(round(x + (bw - ds.x) * 0.5), round(y + ts.y + LINE_GAP)),
        d_sz, 0, DATE_COLOR,
      )
