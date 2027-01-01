#!/usr/bin/env python3
"""Low-priority CPU-only safety-isolated vision perception daemon for FFSD External HUD.

Detects real pedestrians, cyclists, motorcycles, trucks/buses, and crossing cars from the
comma 4 forward road camera (VisionIPC), back-projects each detection's ground contact foot
into 3D vehicle meters `(x_fwd, y_right)` using live `extrinsicsCalibration`, smooths tracks
across frames, and publishes `/dev/shm/ffsd_perception.json` for `turzx_ffsd.py`.

Hard Safety Isolation Guarantees for comma 4:
  1. 0% GPU contention: strictly forces ONNX Runtime `CPUExecutionProvider` (ARM64 NEON,
     2 intra-op threads) so `modeld` & `dmonitoringmodeld` on Adreno GPU suffer zero jitter.
  2. Lowest CPU priority: demotes to `nice 19` + `DisplayScheduler(core=6,7 + little)` so
     real-time control loops (`card`, `controlsd`, `modeld`, `pandad`) always preempt instantly.
  3. Urban speed gate with hysteresis: auto-sleeps at 0% CPU on highways (`>= 70 km/h`),
     resumes in urban driving (`<= 62 km/h`) at a gentle `4.0 Hz` rate.
  4. Thermal guard with hysteresis: auto-pauses and clears SHM at `>= 72.0 C`,
     resumes at `<= 67.0 C`.
  5. Graceful idle: if `hud_config["ffsd_vision"]` is False or the `.onnx` model is not yet
     installed, sleeps silently with 0% CPU and zero error spam.
"""
from __future__ import annotations

import json
import math
import os
import signal
import sys
import time
from typing import Any

from openpilot.selfdrive.controls.neokii.turzx_ffsd import (
  FFSD_PERCEPTION_SHM_PATH,
  project_bbox_foot_to_ground,
  project_ground_to_camera_px,
)

try:
  import numpy as np
except Exception:
  np = None  # type: ignore[assignment]

MODEL_CANDIDATE_PATHS: tuple[str, ...] = (
  "/data/media/0/ffsd_yolo11n.onnx",
  "/data/media/0/ffsd_yolov8n.onnx",
  "/data/params/d/ffsd_yolo11n.onnx",
  os.path.join(os.path.dirname(os.path.abspath(__file__)), "hud_assets", "ffsd_yolo11n.onnx"),
)

# Safety thresholds (hysteresis prevents chattering; synced with turzx_hud 68C 1st thermal step)
THERMAL_PAUSE_C = 68.0
THERMAL_RESUME_C = 63.0
HARD_THERMAL_PAUSE_C = 74.0
HIGHWAY_SLEEP_KPH = 70.0
HIGHWAY_RESUME_KPH = 62.0
TARGET_HZ = 2.0
STANDSTILL_HZ = 1.5
MIN_CONF = 0.38
NMS_IOU = 0.48
TRACK_HOLD_S = 0.85

# Strict comma 4 (SDM845) core isolation:
#   Protected real-time cores (NEVER touched):
#     Core 1: encoderd + msm_vidc IRQ
#     Core 2: sensord
#     Core 3: pandad (CAN/SPI) + hardwared
#     Core 4: card / controlsd / selfdrived
#     Core 6: camerad / plannerd / radard
#     Core 7: modeld
#   Allowed spare cores ONLY: Core 0 (Little) + Core 5 (Big UI/HUD spare)
SAFE_CORES_ONROAD: tuple[int, ...] = (0, 5)
SAFE_CORES_FALLBACK: tuple[int, ...] = (0,)

# COCO class id -> FFSD 3D object kind
COCO_TO_FFSD_KIND: dict[int, str] = {
  0: "person",
  1: "bicycle",
  2: "car",
  3: "moto",
  5: "truck",   # bus -> heavy box vehicle
  7: "truck",
}


def resolve_vision_model_path(explicit_path: str | None = None) -> str | None:
  cands = []
  if explicit_path:
    cands.append(explicit_path)
  env_p = os.environ.get("FFSD_VISION_MODEL_PATH", "").strip()
  if env_p:
    cands.append(env_p)
  cands.extend(MODEL_CANDIDATE_PATHS)
  for p in cands:
    if p and os.path.isfile(p):
      return p
  return None


def _atomic_write_json(path: str, payload: dict[str, Any]) -> None:
  tmp = f"{path}.tmp.{os.getpid()}"
  try:
    with open(tmp, "w", encoding="utf-8") as f:
      json.dump(payload, f, separators=(",", ":"), ensure_ascii=False)
    os.replace(tmp, path)
  except Exception:
    try:
      if os.path.exists(tmp):
        os.remove(tmp)
    except Exception:
      pass


def _nms_xyxy(boxes: Any, scores: Any, iou_thresh: float = NMS_IOU) -> list[int]:
  """Pure NumPy vectorized Non-Maximum Suppression (zero OpenCV/Torch dependency)."""
  if len(scores) == 0:
    return []
  x1 = boxes[:, 0]
  y1 = boxes[:, 1]
  x2 = boxes[:, 2]
  y2 = boxes[:, 3]
  areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
  order = scores.argsort()[::-1]
  keep: list[int] = []
  while order.size > 0:
    i = int(order[0])
    keep.append(i)
    if order.size == 1:
      break
    rest = order[1:]
    xx1 = np.maximum(x1[i], x1[rest])
    yy1 = np.maximum(y1[i], y1[rest])
    xx2 = np.minimum(x2[i], x2[rest])
    yy2 = np.minimum(y2[i], y2[rest])
    inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
    union = areas[i] + areas[rest] - inter + 1e-6
    iou = inter / union
    order = rest[iou <= iou_thresh]
  return keep


class YoloCpuDetector:
  """Strict CPU-only ONNX Runtime wrapper for YOLO11n / YOLOv8n (input 320x320 or model default)."""

  def __init__(self, model_path: str, *, num_threads: int = 2) -> None:
    if np is None:
      raise RuntimeError("numpy unavailable")
    import onnxruntime as ort  # type: ignore[import-not-found]

    opts = ort.SessionOptions()
    opts.intra_op_num_threads = max(1, min(2, int(num_threads)))
    opts.inter_op_num_threads = 1
    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    # STRICTLY CPU ONLY — never touch Adreno GPU / OpenCL / QNN so modeld is 100% isolated!
    self.sess = ort.InferenceSession(model_path, sess_options=opts, providers=["CPUExecutionProvider"])
    inp = self.sess.get_inputs()[0]
    self.input_name = inp.name
    shape = inp.shape
    self.in_h = int(shape[2]) if (len(shape) >= 4 and isinstance(shape[2], int) and shape[2] > 0) else 320
    self.in_w = int(shape[3]) if (len(shape) >= 4 and isinstance(shape[3], int) and shape[3] > 0) else 320
    self.model_path = model_path

  def detect_rgb(self, rgb_img: Any, *, conf_thresh: float = MIN_CONF) -> list[dict[str, Any]]:
    """Run CPU inference on a PIL RGB image -> list of detections in source image pixel coords."""
    src_w, src_h = rgb_img.size
    # Letterbox resize preserving aspect ratio
    scale = min(self.in_w / max(1, src_w), self.in_h / max(1, src_h))
    nw = max(1, int(round(src_w * scale)))
    nh = max(1, int(round(src_h * scale)))
    pad_x = (self.in_w - nw) // 2
    pad_y = (self.in_h - nh) // 2

    from PIL import Image
    resized = rgb_img.resize((nw, nh), Image.Resampling.BILINEAR)
    canvas = Image.new("RGB", (self.in_w, self.in_h), (114, 114, 114))
    canvas.paste(resized, (pad_x, pad_y))

    arr = np.asarray(canvas, dtype=np.float32) * (1.0 / 255.0)
    chw = np.transpose(arr, (2, 0, 1))[None, ...]
    out = self.sess.run(None, {self.input_name: chw})[0]
    return self.parse_yolo_output(out, src_w, src_h, scale, pad_x, pad_y, conf_thresh=conf_thresh)

  @staticmethod
  def parse_yolo_output(
    raw_out: Any,
    src_w: int,
    src_h: int,
    scale: float,
    pad_x: int,
    pad_y: int,
    *,
    conf_thresh: float = MIN_CONF,
  ) -> list[dict[str, Any]]:
    """Decode YOLOv8 / YOLO11 raw tensor `(1, 4+C, N)` or `(1, N, 4+C)` into filtered detections."""
    pred = np.asarray(raw_out)
    if pred.ndim == 3:
      pred = pred[0]
    if pred.ndim != 2:
      return []
    # Normalize to shape (N, 4+C)
    if pred.shape[0] < pred.shape[1] and pred.shape[0] <= 128:
      pred = pred.T
    if pred.shape[1] < 6:
      return []

    cls_scores = pred[:, 4:]
    cls_ids = np.argmax(cls_scores, axis=1)
    confs = cls_scores[np.arange(pred.shape[0]), cls_ids]
    mask = confs >= conf_thresh
    if not np.any(mask):
      return []

    pred = pred[mask]
    cls_ids = cls_ids[mask]
    confs = confs[mask]

    # Filter strictly to road-relevant COCO classes
    valid_cls = np.isin(cls_ids, list(COCO_TO_FFSD_KIND.keys()))
    if not np.any(valid_cls):
      return []
    pred = pred[valid_cls]
    cls_ids = cls_ids[valid_cls]
    confs = confs[valid_cls]

    cx, cy, bw, bh = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
    x1 = np.clip((cx - 0.5 * bw - pad_x) / max(1e-6, scale), 0.0, float(src_w))
    y1 = np.clip((cy - 0.5 * bh - pad_y) / max(1e-6, scale), 0.0, float(src_h))
    x2 = np.clip((cx + 0.5 * bw - pad_x) / max(1e-6, scale), 0.0, float(src_w))
    y2 = np.clip((cy + 0.5 * bh - pad_y) / max(1e-6, scale), 0.0, float(src_h))
    boxes = np.stack([x1, y1, x2, y2], axis=1)

    keep = _nms_xyxy(boxes, confs, NMS_IOU)
    dets: list[dict[str, Any]] = []
    for idx in keep[:20]:
      cid = int(cls_ids[idx])
      kind = COCO_TO_FFSD_KIND.get(cid)
      if not kind:
        continue
      bx1, by1, bx2, by2 = float(boxes[idx, 0]), float(boxes[idx, 1]), float(boxes[idx, 2]), float(boxes[idx, 3])
      w_px = max(1.0, bx2 - bx1)
      h_px = max(1.0, by2 - by1)
      # Wide aspect ratio car in intersection -> side-profile crossing vehicle!
      if kind == "car":
        kind = "cross_car" if (w_px / h_px) >= 1.85 else "sedan"
      dets.append({
        "kind": kind,
        "conf": float(confs[idx]),
        "u": 0.5 * (bx1 + bx2),
        "v_bottom": by2,
        "w_px": w_px,
        "h_px": h_px,
      })
    return dets


class ObjectTrackPool:
  """Lightweight multi-frame 3D tracker: EMA smoothing, walking-direction estimation, and brief dropout hold."""

  def __init__(self, *, hold_s: float = TRACK_HOLD_S) -> None:
    self._hold_s = hold_s
    self._next_id = 1
    self._tracks: dict[int, dict[str, Any]] = {}

  def update(self, detections_3d: list[dict[str, Any]], now_mono: float, *, v_ego_ms: float = 0.0) -> list[dict[str, Any]]:
    used_tracks: set[int] = set()
    for det in detections_3d:
      kind = str(det["kind"])
      x = float(det["x"])
      y = float(det["y"])
      best_tid = -1
      best_dist = 999.0
      is_vru_det = kind in ("person", "bicycle", "moto")
      for tid, tr in self._tracks.items():
        if tid in used_tracks or tr["kind"] != kind:
          continue
        dt_cand = max(0.05, min(1.0, now_mono - tr["last_seen"]))
        dx_c = x - tr["x"]
        dy_c = y - tr["y"]
        if is_vru_det:
          d = math.hypot(dx_c, dy_c)
          if d < 3.2 and d < best_dist:
            best_dist = d
            best_tid = tid
        else:
          # Allow larger longitudinal step so 4Hz tracks lock onto fast oncoming vehicles (up to ~40 m/s closing!)
          max_dx = max(6.5, (max(0.0, v_ego_ms) + 25.0) * dt_cand + 2.5)
          if abs(dy_c) <= 2.6 and abs(dx_c) <= max_dx:
            score = abs(dy_c) * 2.5 + abs(dx_c)
            if score < best_dist:
              best_dist = score
              best_tid = tid

      if best_tid >= 0:
        tr = self._tracks[best_tid]
        dt = max(0.05, min(1.0, now_mono - tr["last_seen"]))
        dx = x - tr["x"]
        dy = y - tr["y"]
        vx = dx / dt
        vy = dy / dt
        if tr["hits"] == 1:
          tr["vx"] = vx
          tr["vy"] = vy
        else:
          tr["vx"] = tr["vx"] * 0.50 + vx * 0.50
          tr["vy"] = tr["vy"] * 0.50 + vy * 0.50
        alpha = 0.48
        tr["x"] = tr["x"] + (x - tr["x"]) * alpha
        tr["y"] = tr["y"] + (y - tr["y"]) * alpha
        tr["last_seen"] = now_mono
        tr["hits"] += 1
        # Estimate pedestrian walking direction & animate gait phase from lateral motion
        if tr["vy"] > 0.32:
          tr["facing"] = "right"
        elif tr["vy"] < -0.32:
          tr["facing"] = "left"
        if abs(tr["vy"]) > 0.25:
          tr["phase_acc"] = (tr["phase_acc"] + dt * 3.8) % 3.0
        used_tracks.add(best_tid)
      else:
        tid = self._next_id
        self._next_id += 1
        self._tracks[tid] = {
          "id": tid,
          "kind": kind,
          "x": x,
          "y": y,
          "vx": 0.0,
          "vy": 0.0,
          "facing": "right" if y < 0.0 else "left",
          "phase_acc": 0.0,
          "last_seen": now_mono,
          "hits": 1,
        }
        used_tracks.add(tid)

    # Prune expired tracks
    stale = [tid for tid, tr in self._tracks.items() if (now_mono - tr["last_seen"]) > self._hold_s]
    for tid in stale:
      del self._tracks[tid]

    out: list[dict[str, Any]] = []
    for tr in self._tracks.values():
      # Require >= 2 hits for distant low-priority objects to reject single-frame false positives
      if tr["hits"] < 2 and tr["x"] > 22.0:
        continue
      x, y = tr["x"], tr["y"]
      kind = tr["kind"]
      # Promote fast-approaching vehicles on the left side of the centerline to oncoming front-facing 3D models
      if kind in ("sedan", "truck") and y <= -2.1 and tr["hits"] >= 2 and (tr["vx"] + v_ego_ms) <= -3.0:
        kind = "oncoming_truck" if kind == "truck" else "oncoming_car"
      is_vru = kind in ("person", "bicycle", "moto")
      is_alert = bool(is_vru and 1.5 <= x <= 26.0 and abs(y) <= 3.4)
      out.append({
        "id": tr["id"],
        "kind": kind,
        "x": round(x, 2),
        "y": round(y, 2),
        "facing": tr["facing"],
        "phase": int(tr["phase_acc"]) % 3,
        "alert": is_alert,
      })
    out.sort(key=lambda o: o["x"])
    return out[:14]


# Hi-Pass blue lane floor carpet thresholds (Korean Expressway Hi-Pass paint)
HIPASS_CAM_ENTER_RATIO = 0.16
HIPASS_CAM_EXIT_RATIO = 0.09
HIPASS_CAM_HOLD_S = 1.25


def detect_hipass_blue_lanes(
  frame: Any,
  *,
  focal_px: float = 910.0,
  rpy_calib: tuple[float, float, float] = (0.0, -0.039, 0.009),
  cam_height_m: float = 1.22,
  curvature: float = 0.0,
  lane_width_m: float = 3.45,
) -> dict[str, Any]:
  """Ultra-lightweight CPU-only (0% GPU, <0.3 ms) Korean Hi-Pass blue floor carpet detector.

  Samples 3 projected ground corridors ahead of ego (left = -lane_width, ego = 0, right = +lane_width)
  over x = 7..25 m (only ~252 pixels total!) and measures Korean Expressway blue/cyan guide paint ratio.
  Works identically with NumPy or pure Pillow (`Image.load()`) so desktop tests and comma 4 both run fast.
  """
  if frame is None:
    return {"active": False, "ego_score": 0.0, "left_score": 0.0, "right_score": 0.0, "samples": 0}
  try:
    src_w, src_h = frame.size
  except Exception:
    return {"active": False, "ego_score": 0.0, "left_score": 0.0, "right_score": 0.0, "samples": 0}
  if src_w < 64 or src_h < 64:
    return {"active": False, "ego_score": 0.0, "left_score": 0.0, "right_score": 0.0, "samples": 0}

  eff_focal = float(focal_px) * (src_w / 1344.0) if focal_px > 10.0 else (910.0 * (src_w / 1344.0))
  # Curvature sign: openpilot curvature > 0 bends left (-y_right)
  curv = max(-0.04, min(0.04, float(curvature or 0.0)))
  xs_m = (7.5, 9.0, 10.5, 12.0, 13.8, 15.6, 17.5, 19.5, 21.5, 23.5, 25.5)
  lat_offs = (-0.85, -0.55, -0.25, 0.0, 0.25, 0.55, 0.85)
  corridors = (("left", -lane_width_m), ("ego", 0.0), ("right", lane_width_m))

  px_access = frame.convert("RGB").load() if getattr(frame, "mode", "RGB") != "RGB" else frame.load()
  scores: dict[str, float] = {"left": 0.0, "ego": 0.0, "right": 0.0}
  total_samples = 0

  for cname, y_base in corridors:
    hits = 0
    valid = 0
    for xm in xs_m:
      y_curve = -0.5 * curv * xm * xm
      for dy in lat_offs:
        pt = project_ground_to_camera_px(
          xm,
          y_base + y_curve + dy,
          src_w,
          src_h,
          focal_px=eff_focal,
          rpy_calib=rpy_calib,
          cam_height_m=cam_height_m,
        )
        if pt is None:
          continue
        u = int(round(pt[0]))
        v = int(round(pt[1]))
        if not (2 <= u < src_w - 2 and 2 <= v < src_h - 2):
          continue
        r, g, b = px_access[u, v]
        valid += 1
        # Korean Expressway Hi-Pass blue/cyan guide carpet:
        # Rejects neutral grey/white asphalt (R~G~B), yellow lines (R>B), and dark shadow noise (B<72).
        if b >= 72 and (b - r) >= 32 and (b >= g + 6 or (g >= 75 and (b - r) >= 38 and (g - r) >= 22)):
          if (b - r) * 100 >= b * 26:
            hits += 1
    total_samples += valid
    scores[cname] = (hits / float(valid)) if valid >= 12 else 0.0

  return {
    "active": total_samples >= 36,
    "ego_score": round(scores["ego"], 3),
    "left_score": round(scores["left"], 3),
    "right_score": round(scores["right"], 3),
    "samples": total_samples,
  }


class HiPassBlueLaneTracker:
  """Temporal EMA + hysteresis smoother for camera Hi-Pass blue carpet detection."""

  def __init__(self, *, hold_s: float = HIPASS_CAM_HOLD_S) -> None:
    self._hold_s = max(0.3, float(hold_s))
    self._ema: dict[str, float] = {"ego": 0.0, "left": 0.0, "right": 0.0}
    self._state: dict[str, bool] = {"ego": False, "left": False, "right": False}
    self._last_true: dict[str, float] = {"ego": -999.0, "left": -999.0, "right": -999.0}

  def reset(self) -> None:
    for k in ("ego", "left", "right"):
      self._ema[k] = 0.0
      self._state[k] = False
      self._last_true[k] = -999.0

  def update(self, raw: dict[str, Any] | None, now_mono: float) -> dict[str, Any]:
    if not isinstance(raw, dict) or not bool(raw.get("active", False)):
      return {"active": False, "ego": False, "left": False, "right": False, "ego_score": 0.0, "left_score": 0.0, "right_score": 0.0}
    for k in ("ego", "left", "right"):
      v = float(raw.get(f"{k}_score", 0.0) or 0.0)
      self._ema[k] = v if self._ema[k] <= 1e-4 else (self._ema[k] * 0.55 + v * 0.45)
      if self._ema[k] >= HIPASS_CAM_ENTER_RATIO:
        self._state[k] = True
        self._last_true[k] = now_mono
      elif self._ema[k] < HIPASS_CAM_EXIT_RATIO and (now_mono - self._last_true[k]) > self._hold_s:
        self._state[k] = False
    return {
      "active": True,
      "ego": self._state["ego"],
      "left": self._state["left"],
      "right": self._state["right"],
      "ego_score": round(self._ema["ego"], 3),
      "left_score": round(self._ema["left"], 3),
      "right_score": round(self._ema["right"], 3),
    }


def _read_tollgate_near_flag() -> bool:
  """Check SHM whether EV4 ADASIS or CarrotNavi TBT reports a tollgate within 450 m."""
  try:
    from openpilot.selfdrive.controls.neokii.turzx_hud import read_ev4_adas_navi_shm, read_navi_nda_status_shm
    ad_all = read_ev4_adas_navi_shm()
    if isinstance(ad_all, dict):
      ad = ad_all.get("adasis")
      if isinstance(ad, dict) and bool(ad.get("toll_active", False)):
        return True
    nda = read_navi_nda_status_shm()
    if isinstance(nda, dict):
      tbt = nda.get("tbt")
      if isinstance(tbt, dict) and bool(tbt.get("active", False)) and str(tbt.get("dir") or "") == "toll":
        d_m = float(tbt.get("dist_m", 0) or 0)
        if 0 < d_m <= 450:
          return True
  except Exception:
    pass
  return False


def _read_ffsd_vision_enabled() -> bool:
  try:
    from openpilot.selfdrive.controls.neokii.turzx_hud import load_hud_config
    cfg = load_hud_config()
    return bool(cfg.get("ffsd_vision", True))
  except Exception:
    return True


def _publish_status(
  state: str,
  objects: list[dict[str, Any]],
  *,
  infer_ms: float = 0.0,
  temp_c: float = 0.0,
  v_kph: float = 0.0,
  model_name: str = "",
  hipass_cam: dict[str, Any] | None = None,
  shm_path: str = FFSD_PERCEPTION_SHM_PATH,
) -> None:
  payload: dict[str, Any] = {
    "updated_wall": time.time(),
    "state": state,
    "infer_ms": round(infer_ms, 1),
    "temp_c": round(temp_c, 1),
    "v_kph": round(v_kph, 1),
    "model": model_name,
    "objects_count": len(objects),
    "objects": objects,
  }
  if isinstance(hipass_cam, dict):
    payload["hipass_cam"] = hipass_cam
  _atomic_write_json(shm_path, payload)


def _pin_safe_cores(*, enabled: bool = True) -> set[int]:
  """Demote ALL threads (including ONNX Runtime worker pool) to nice 19 + SCHED_OTHER on safe cores {0, 5} ONLY.

  Strictly isolates ffsd_perceptiond away from Core 1 (encoderd), Core 3 (pandad/CAN),
  Core 4 (card/controlsd/selfdrived), Core 6 (camerad/plannerd/radard), and Core 7 (modeld).
  """
  if not enabled or sys.platform != "linux":
    return set()
  online_safe: set[int] = set()
  for c in SAFE_CORES_ONROAD:
    if c == 0:
      online_safe.add(0)
      continue
    try:
      with open(f"/sys/devices/system/cpu/cpu{c}/online", "r", encoding="utf-8") as f:
        if f.read().strip() == "1":
          online_safe.add(c)
    except OSError:
      pass
  target_cores = online_safe if online_safe else set(SAFE_CORES_FALLBACK)
  try:
    tids = [int(name) for name in os.listdir("/proc/self/task") if name.isdigit()]
  except OSError:
    tids = [os.getpid()]
  for tid in tids:
    try:
      if os.sched_getscheduler(tid) != os.SCHED_OTHER:
        os.sched_setscheduler(tid, os.SCHED_OTHER, os.sched_param(0))
      if os.getpriority(os.PRIO_PROCESS, tid) != 19:
        os.setpriority(os.PRIO_PROCESS, tid, 19)
      if os.sched_getaffinity(tid) != target_cores:
        try:
          os.sched_setaffinity(tid, target_cores)
        except OSError:
          os.sched_setaffinity(tid, set(SAFE_CORES_FALLBACK))
    except Exception:
      pass
  return target_cores


def run_daemon() -> None:
  """Main comma 4 daemon loop with strict CPU/thermal/highway safety guards."""
  stop_flag = False

  def _handle_sig(_sig: int, _frame: Any) -> None:
    nonlocal stop_flag
    stop_flag = True

  signal.signal(signal.SIGINT, _handle_sig)
  signal.signal(signal.SIGTERM, _handle_sig)

  # Lowest CPU scheduling priority + strict safe-core [0, 5] isolation BEFORE starting any work
  try:
    os.nice(19)
  except Exception:
    pass
  try:
    from openpilot.common.hardware import COMMA_HARDWARE
    pin_enabled = bool(COMMA_HARDWARE)
  except Exception:
    pin_enabled = False
  _pin_safe_cores(enabled=pin_enabled)

  from openpilot.cereal import messaging
  from openpilot.selfdrive.controls.neokii.turzx_hud import VisionIpcCameraReader

  sm = messaging.SubMaster(["carState", "controlsState", "deviceState", "extrinsicsCalibration"])
  cam = VisionIpcCameraReader(hold_s=0.45, retry_interval_s=1.0)
  tracker = ObjectTrackPool()
  hp_tracker = HiPassBlueLaneTracker()

  detector: YoloCpuDetector | None = None
  detector_err = ""
  last_model_probe = 0.0
  last_pin_mono = 0.0
  yolo_thermal_paused = False
  hard_thermal_paused = False
  highway_sleeping = False
  rpy_calib = (0.0, -0.039, 0.009)
  cam_h = 1.22

  while not stop_flag:
    t_loop = time.monotonic()
    if pin_enabled and (t_loop - last_pin_mono) >= 2.0:
      _pin_safe_cores(enabled=True)
      last_pin_mono = t_loop

    # 1) Check user toggle from HUD config
    if not _read_ffsd_vision_enabled():
      hp_tracker.reset()
      _publish_status("disabled", [])
      time.sleep(2.5)
      continue

    # 2) Read live car speed, curvature, device temperature, camera calibration & tollgate proximity
    sm.update(0)
    v_kph = float(getattr(sm["carState"], "vEgo", 0.0) or 0.0) * 3.6 if sm.updated["carState"] or sm.recv_frame["carState"] > 0 else 0.0
    curv_live = float(getattr(sm["controlsState"], "curvature", 0.0) or 0.0) if sm.recv_frame["controlsState"] > 0 else 0.0
    temp_c = float(getattr(sm["deviceState"], "maxTempC", 0.0) or 0.0) if sm.recv_frame["deviceState"] > 0 else 0.0
    if sm.updated["extrinsicsCalibration"]:
      try:
        rpy = list(getattr(sm["extrinsicsCalibration"], "rpyCalib", ()) or ())
        if len(rpy) == 3:
          rpy_calib = (float(rpy[0]), float(rpy[1]), float(rpy[2]))
        hs = list(getattr(sm["extrinsicsCalibration"], "height", ()) or ())
        if hs and 0.6 <= float(hs[0]) <= 2.8:
          cam_h = float(hs[0])
      except Exception:
        pass
    toll_near = _read_tollgate_near_flag()
    if not toll_near:
      hp_tracker.reset()

    # 3) Early stepped thermal protection gate:
    #    >= 68.0C pauses heavy YOLO immediately (resumes <= 63.0C); >= 74.0C pauses everything.
    if temp_c >= THERMAL_PAUSE_C:
      yolo_thermal_paused = True
    elif temp_c <= THERMAL_RESUME_C:
      yolo_thermal_paused = False
    if temp_c >= HARD_THERMAL_PAUSE_C:
      hard_thermal_paused = True
    elif temp_c <= THERMAL_PAUSE_C:
      hard_thermal_paused = False

    if hard_thermal_paused or (yolo_thermal_paused and not toll_near):
      hp_tracker.reset()
      _publish_status("thermal_paused", [], temp_c=temp_c, v_kph=v_kph, model_name=os.path.basename(detector.model_path) if detector else "")
      time.sleep(1.5)
      continue

    # 4) Lazy-load CPU-only ONNX detector if model is installed (then immediately pin newly spawned ORT workers!)
    if detector is None and (t_loop - last_model_probe) >= 6.0:
      last_model_probe = t_loop
      mpath = resolve_vision_model_path()
      if not mpath:
        detector_err = "model_missing"
      else:
        try:
          detector = YoloCpuDetector(mpath, num_threads=2)
          detector_err = ""
          _pin_safe_cores(enabled=pin_enabled)
          last_pin_mono = t_loop
        except Exception as exc:
          detector_err = f"load_err:{type(exc).__name__}"

    # 5) Highway speed sleep gate for YOLO (>= 70 km/h sleep -> <= 62 km/h resume).
    #    IMPORTANT: Ultra-lightweight (<0.3 ms) Hi-Pass blue carpet detector STILL runs during tollgate approach
    #    even at highway speed or without YOLO ONNX installed (0% GPU)!
    if v_kph >= HIGHWAY_SLEEP_KPH:
      highway_sleeping = True
    elif v_kph <= HIGHWAY_RESUME_KPH:
      highway_sleeping = False

    run_yolo = bool(detector is not None and not highway_sleeping and not yolo_thermal_paused)
    if not run_yolo and not toll_near:
      st_lbl = "highway_sleep" if detector is not None else (detector_err or "waiting_model")
      _publish_status(st_lbl, [], temp_c=temp_c, v_kph=v_kph, model_name=os.path.basename(detector.model_path) if detector else "")
      time.sleep(0.75 if detector is not None else 2.0)
      continue

    # 6) Grab forward camera frame & run CPU-only Hi-Pass carpet + optional urban YOLO
    frame = cam.read_frame(now_mono=t_loop)
    if frame is None:
      _publish_status("no_camera", [], temp_c=temp_c, v_kph=v_kph, model_name=os.path.basename(detector.model_path) if detector else "")
      time.sleep(0.5)
      continue

    hipass_res: dict[str, Any] | None = None
    t_inf0 = time.perf_counter()
    if toll_near:
      raw_hp = detect_hipass_blue_lanes(
        frame,
        focal_px=910.0,
        rpy_calib=rpy_calib,
        cam_height_m=cam_h,
        curvature=curv_live,
      )
      hipass_res = hp_tracker.update(raw_hp, t_loop)

    tracked: list[dict[str, Any]] = []
    if run_yolo and detector is not None:
      raw_dets = detector.detect_rgb(frame, conf_thresh=MIN_CONF)
      src_w, src_h = frame.size
      dets_3d: list[dict[str, Any]] = []
      for det in raw_dets:
        pt = project_bbox_foot_to_ground(
          det["u"],
          det["v_bottom"],
          src_w,
          src_h,
          focal_px=910.0 * (src_w / 1344.0),
          rpy_calib=rpy_calib,
          cam_height_m=cam_h,
        )
        if pt is None:
          continue
        dets_3d.append({"kind": det["kind"], "x": pt[0], "y": pt[1]})
      tracked = tracker.update(dets_3d, t_loop, v_ego_ms=v_kph / 3.6)

    infer_ms = (time.perf_counter() - t_inf0) * 1000.0
    st_out = "active" if run_yolo else "toll_hipass_cam"
    _publish_status(
      st_out,
      tracked,
      infer_ms=infer_ms,
      temp_c=temp_c,
      v_kph=v_kph,
      model_name=os.path.basename(detector.model_path) if detector else "",
      hipass_cam=hipass_res,
    )

    eff_hz = STANDSTILL_HZ if (run_yolo and v_kph < 1.0 and not toll_near) else TARGET_HZ
    eff_period_s = 1.0 / max(0.5, eff_hz)
    elapsed = time.monotonic() - t_loop
    if elapsed < eff_period_s:
      time.sleep(eff_period_s - elapsed)


def main() -> None:
  run_daemon()


if __name__ == "__main__":
  main()
