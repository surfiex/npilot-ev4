"""Non-realtime onroad daemon for front green-light detection on qNarrowRoadEncodeData.

Pinned strictly to SAFE_CORES_ONROAD = (0, 5) at SCHED_OTHER nice 19 (matching ffsd_perceptiond).
Decodes ONLY while standing; enforces kova_greenlag_1230 200ms frame freshness guard and drains
carState before every frame. Never exits on decoder error (prevents processNotRunning).
"""
from __future__ import annotations

import json
import os
import signal
import time
from typing import Any

from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.common.realtime import set_core_affinity
from openpilot.selfdrive.controls.neokii.ev4_feature_diag import log_feature_event
from openpilot.selfdrive.controls.neokii.front_green_detect import (
  BLINKER_HELD, GO, H264Decoder, NONE, BlinkerGate, GreenStart, candidates, yuv420_to_rgb24,
)
from openpilot.selfdrive.controls.ntune import ntune_scc_get

FRONT_GREEN_SHM_PATH = "/dev/shm/ev4_front_green.json"
SAFE_CORES_ONROAD = (0, 5)
FRESH_NS = 200_000_000  # 0.2s CLOCK_BOOTTIME frame freshness limit
V4L2_BUF_FLAG_KEYFRAME = 0x8


def _atomic_write_json(path: str, data: dict[str, Any]) -> None:
  tmp = f"{path}.tmp.{os.getpid()}"
  try:
    with open(tmp, "w", encoding="utf-8") as f:
      json.dump(data, f, separators=(",", ":"), ensure_ascii=False)
    os.replace(tmp, path)
  except Exception:
    try:
      if os.path.exists(tmp):
        os.remove(tmp)
    except OSError:
      pass


def _pin_safe_cores() -> None:
  if not COMMA_HARDWARE:
    return
  try:
    online = []
    for c in SAFE_CORES_ONROAD:
      p = f"/sys/devices/system/cpu/cpu{c}/online"
      if not os.path.exists(p):
        online.append(c)
        continue
      try:
        with open(p, encoding="utf-8") as f:
          if f.read().strip() == "1":
            online.append(c)
      except OSError:
        pass
    target = online or [0]
    try:
      set_core_affinity(target)
    except Exception:
      pass
    sched_other = getattr(os, "SCHED_OTHER", 0)
    sched_param = os.sched_param(0) if hasattr(os, "sched_param") else None
    prio_proc = getattr(os, "PRIO_PROCESS", 0)
    for tid_s in os.listdir("/proc/self/task"):
      tid = int(tid_s)
      try:
        os.sched_setaffinity(tid, set(target))
      except OSError:
        pass
      if sched_param is not None and hasattr(os, "sched_setscheduler"):
        try:
          os.sched_setscheduler(tid, sched_other, sched_param)
        except OSError:
          pass
      if hasattr(os, "setpriority"):
        try:
          os.setpriority(prio_proc, tid, 19)
        except OSError:
          pass
  except Exception:
    pass


def _now_boottime_ns() -> int:
  try:
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)
  except AttributeError:
    return time.monotonic_ns()


def _write_status(
  *,
  enabled: bool,
  go: bool,
  state: int,
  blinker_held: bool,
  frame_ts_ns: int,
  go_on_ns: int,
  lag_ms: float | None,
  red_count: int,
  compute_ms: float,
  standing: bool = False,
) -> None:
  _atomic_write_json(FRONT_GREEN_SHM_PATH, {
    "enabled": bool(enabled),
    "go": bool(go),
    "state": int(state),
    "blinker_held": bool(blinker_held),
    "frame_timestamp_sof_ns": int(frame_ts_ns),
    "go_on_ns": int(go_on_ns),
    "lag_ms": (min(-0.1, round(float(lag_ms), 1)) if float(lag_ms) < 0.0 else round(float(lag_ms), 1)) if lag_ms is not None else None,
    "red_count": int(red_count),
    "compute_ms": round(float(compute_ms), 2),
    "standing": bool(standing),
    "updated_mono_ns": time.monotonic_ns(),
  })


def main() -> None:
  import openpilot.cereal.messaging as messaging

  running = True

  def _handle_stop(_sig, _frame) -> None:
    nonlocal running
    running = False

  for _sig_name in ("SIGINT", "SIGTERM"):
    _sig = getattr(signal, _sig_name, None)
    if _sig is not None:
      signal.signal(_sig, _handle_stop)

  _pin_safe_cores()
  last_pin_mono = time.monotonic()

  cs_sock = messaging.sub_sock("carState", conflate=False)
  enc_sock = messaging.sub_sock("qNarrowRoadEncodeData", conflate=False)

  decoder: H264Decoder | None = None
  gs = GreenStart()
  gate = BlinkerGate()
  wait_key = True
  standing = False
  left_blink = False
  right_blink = False
  prev_est = 0
  prev_go = False
  last_lag_ms: float | None = None
  last_write_mono = 0.0
  last_err_log_mono = 0.0

  def _drain_car_state() -> None:
    nonlocal standing, left_blink, right_blink
    try:
      cs_msgs = messaging.drain_sock(cs_sock, wait_for_one=False)
    except Exception:
      return
    now_boot = _now_boottime_ns()
    now_mono = time.monotonic_ns()
    boot_offset_ns = now_boot - now_mono
    for cmsg in cs_msgs:
      try:
        cs = cmsg.carState
        standing = bool(cs.standstill and abs(float(cs.vEgo)) < 0.1)
        left_blink = bool(cs.leftBlinker)
        right_blink = bool(cs.rightBlinker)
        rec_ns = int(cmsg.logMonoTime) + boot_offset_ns if int(getattr(cmsg, "logMonoTime", 0) or 0) > 0 else now_boot
        gate.record(rec_ns * 1e-9, left_blink, right_blink)
      except Exception:
        pass

  def _flush_enc_sock() -> None:
    try:
      messaging.drain_sock_raw(enc_sock, wait_for_one=False)
    except Exception:
      try:
        messaging.drain_sock(enc_sock, wait_for_one=False)
      except Exception:
        pass

  def _reset_stop(publish: bool = False) -> None:
    nonlocal wait_key, prev_est, prev_go, last_lag_ms, last_write_mono
    gs.end()
    gs.__init__()
    gate.event = None
    gate.held = False
    wait_key = True
    prev_est = 0
    prev_go = False
    last_lag_ms = None
    if publish:
      _write_status(
        enabled=True, go=False, state=NONE, blinker_held=False,
        frame_ts_ns=0, go_on_ns=0, lag_ms=None, red_count=0, compute_ms=0.0,
        standing=False,
      )
      last_write_mono = time.monotonic()

  _write_status(enabled=False, go=False, state=NONE, blinker_held=False, frame_ts_ns=0, go_on_ns=0, lag_ms=None, red_count=0, compute_ms=0.0, standing=False)

  try:
    while running:
      now_m = time.monotonic()
      if (now_m - last_pin_mono) >= 2.0:
        last_pin_mono = now_m
        _pin_safe_cores()

      try:
        enabled = float(ntune_scc_get("frontGreenGo")) >= 0.5
      except Exception:
        enabled = False

      if not enabled:
        if decoder is not None:
          try:
            decoder.close()
          except Exception:
            pass
          decoder = None
        _flush_enc_sock()
        _drain_car_state()
        _reset_stop(publish=False)
        last_lag_ms = None
        _write_status(enabled=False, go=False, state=NONE, blinker_held=False, frame_ts_ns=0, go_on_ns=0, lag_ms=None, red_count=0, compute_ms=0.0, standing=False)
        time.sleep(0.5)
        continue

      if decoder is None:
        try:
          decoder = H264Decoder()
          _flush_enc_sock()
          _drain_car_state()
        except Exception as exc:
          _flush_enc_sock()
          _drain_car_state()
          if (now_m - last_err_log_mono) >= 15.0:
            last_err_log_mono = now_m
            log_feature_event("front_green", "decode_error", stage="init", error=str(exc))
          _write_status(enabled=True, go=False, state=NONE, blinker_held=False, frame_ts_ns=0, go_on_ns=0, lag_ms=last_lag_ms, red_count=0, compute_ms=0.0, standing=bool(standing))
          time.sleep(1.0)
          continue

      _drain_car_state()
      try:
        msgs = messaging.drain_sock(enc_sock, wait_for_one=False)
      except Exception:
        msgs = []
      if not msgs:
        if (now_m - last_write_mono) >= 0.25:
          last_write_mono = now_m
          idle_state = gs.state if (standing and gs.state != GO) else NONE
          _write_status(
            enabled=True, go=False, state=idle_state,
            blinker_held=gate.held, frame_ts_ns=0, go_on_ns=0, lag_ms=last_lag_ms,
            red_count=gs.established() if standing else 0, compute_ms=0.0,
            standing=bool(standing),
          )
        time.sleep(0.02)
        continue

      def _merge_worst_stale(
        cur: tuple[int, float | None, bool] | None,
        ts_val: int,
        lag_val: float | None,
        neg_val: bool,
      ) -> tuple[int, float | None, bool]:
        if cur is None:
          return (ts_val, lag_val, neg_val)
        _c_ts, c_lag, c_neg = cur
        if neg_val and not c_neg:
          return (ts_val, lag_val, True)
        if (not c_neg) and (lag_val is not None) and (c_lag is None or lag_val > c_lag):
          return (ts_val, lag_val, False)
        return cur

      pending_stale: tuple[int, float | None, bool] | None = None
      batch_lockout: tuple[int, float | None, bool] | None = None
      for m in msgs:
        if not running:
          break
        try:
          _drain_car_state()
          ed = m.qNarrowRoadEncodeData
          idx = ed.idx
          is_key = bool(idx.flags & V4L2_BUF_FLAG_KEYFRAME)
          ts_ns = int(idx.timestampSof)

          if not standing:
            pending_stale = None
            batch_lockout = None
            if (not wait_key) or gs.state != NONE or gs.tracks or gs.greens_hist or gs.cand_link or (last_lag_ms is not None):
              _reset_stop(publish=True)
            continue

          now_boot_ns = _now_boottime_ns()
          now_s = now_boot_ns * 1e-9
          lag_ns = now_boot_ns - ts_ns
          lag_ms = lag_ns * 1e-6 if ts_ns > 0 else None

          # kova_greenlag_1230: retain worst stale/negative-lag anomaly across batch so peak lag never hides
          if ts_ns <= 0 or lag_ns < 0 or lag_ns >= FRESH_NS:
            wait_key = True
            gs.step(now_s, False, None)
            is_neg = (ts_ns > 0 and lag_ns < 0)
            st_ts = max(0, ts_ns)
            pending_stale = _merge_worst_stale(pending_stale, st_ts, lag_ms, is_neg)
            if is_neg or (lag_ms is not None and lag_ms > 500.0):
              batch_lockout = _merge_worst_stale(batch_lockout, st_ts, lag_ms, is_neg)
            continue

          if lag_ms is not None and lag_ms >= 0.0:
            last_lag_ms = lag_ms

          t_s = ts_ns * 1e-9
          if wait_key:
            if is_key:
              decoder.reset()
              wait_key = False
            else:
              gs.step(t_s, False, None)
              continue

          raw = (bytes(ed.header) if is_key else b"") + bytes(ed.data)
          t0 = time.perf_counter()
          planes = decoder.decode(raw)
          if planes is None:
            gs.step(t_s, False, None)
            continue

          y, u, v = planes
          rgb = yuv420_to_rgb24(y, u, v)
          cands = candidates(rgb)
          st_raw = gs.step(t_s, True, cands)
          ev = gs.events[-1] if (st_raw == GO and gs.events) else None
          gate_t = max(t_s, _now_boottime_ns() * 1e-9)
          go_allowed = gate.step(gate_t, st_raw, ev)
          if left_blink or right_blink:
            go_allowed = False
          st_out = BLINKER_HELD if (st_raw == GO and not go_allowed) else st_raw
          compute_ms = (time.perf_counter() - t0) * 1000.0
          red_cnt = gs.established()

          if red_cnt > 0 and prev_est == 0:
            log_feature_event("front_green", "red_established", red_count=red_cnt, lag_ms=round(lag_ms or 0.0, 1))
          prev_est = red_cnt

          if st_raw == GO and not prev_go:
            log_feature_event(
              "front_green", "green_onset", blinker_held=not go_allowed,
              red_count=red_cnt, lag_ms=round(lag_ms or 0.0, 1), compute_ms=round(compute_ms, 2),
            )
          prev_go = (st_raw == GO)

          go_on_ns = int(ev[0] * 1e9) if ev is not None else 0
          out_go = bool(go_allowed)
          out_state = st_out
          out_ts_ns = ts_ns
          out_lag_ms = lag_ms
          if batch_lockout is not None:
            lk_ts_ns, lk_lag_ms, lk_neg = batch_lockout
            out_go = False
            out_state = NONE
            out_lag_ms = lk_lag_ms
            if lk_neg:
              out_ts_ns = lk_ts_ns
          _write_status(
            enabled=True, go=out_go, state=out_state, blinker_held=bool((not out_go) and st_raw == GO and not go_allowed),
            frame_ts_ns=out_ts_ns, go_on_ns=go_on_ns if out_go else 0, lag_ms=out_lag_ms, red_count=red_cnt, compute_ms=compute_ms,
            standing=True,
          )
          pending_stale = None
          last_write_mono = time.monotonic()
        except Exception as exc:
          if (time.monotonic() - last_err_log_mono) >= 15.0:
            last_err_log_mono = time.monotonic()
            log_feature_event("front_green", "decode_error", stage="loop", error=str(exc))
          wait_key = True
          try:
            gs.step(_now_boottime_ns() * 1e-9, False, None)
          except Exception:
            pass
          _write_status(
            enabled=True, go=False, state=NONE, blinker_held=False,
            frame_ts_ns=0, go_on_ns=0, lag_ms=last_lag_ms, red_count=0, compute_ms=0.0,
            standing=bool(standing),
          )
      if pending_stale is not None and standing:
        eff_st = batch_lockout if batch_lockout is not None else pending_stale
        st_ts_ns, st_lag_ms, _st_neg = eff_st
        if st_lag_ms is not None and st_lag_ms >= 0.0:
          last_lag_ms = st_lag_ms
        _write_status(
          enabled=True, go=False, state=NONE, blinker_held=False,
          frame_ts_ns=st_ts_ns, go_on_ns=0, lag_ms=st_lag_ms,
          red_count=gs.established(), compute_ms=0.0,
          standing=True,
        )
        last_write_mono = time.monotonic()
  finally:
    if decoder is not None:
      try:
        decoder.close()
      except Exception:
        pass
    _write_status(enabled=False, go=False, state=NONE, blinker_held=False, frame_ts_ns=0, go_on_ns=0, lag_ms=None, red_count=0, compute_ms=0.0, standing=False)


if __name__ == "__main__":
  main()
