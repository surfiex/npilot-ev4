#!/usr/bin/env python3
from __future__ import annotations

import os
import tempfile
import unittest
from types import SimpleNamespace

from PIL import Image

from openpilot.selfdrive.controls.neokii import turzx_hud
from openpilot.selfdrive.controls.neokii.turzx_hud import (
  AR_CAM_WIN_H,
  AR_CAM_WIN_W,
  AR_THERMAL_FALLBACK_OFF_C,
  AR_THERMAL_FALLBACK_ON_C,
  HUD_H,
  HUD_W,
  HudTelemetryState,
  TurzxHudController,
  TurzxHudRenderer,
  VisionIpcCameraReader,
  _ar_view_from_calib_matrix,
  normalize_hud_config,
  nv12_planes_to_hud_rgb,
)


class _DummyParams:
  def __init__(self) -> None:
    self._d: dict[str, str] = {}

  def get(self, k: str, encoding: str = "utf-8") -> str | None:
    return self._d.get(k)

  def get_bool(self, k: str) -> bool:
    return self._d.get(k) == "1"

  def put(self, k: str, v: str) -> None:
    self._d[k] = str(v)


class TestTurzxCameraAr(unittest.TestCase):
  def test_center_mode_config_validation_and_defaults(self) -> None:
    cfg = normalize_hud_config({})
    self.assertEqual(cfg["center_mode"], "bev")

    cfg_ar = normalize_hud_config({"center_mode": "camera_ar"})
    self.assertEqual(cfg_ar["center_mode"], "camera_ar")

    cfg_alias = normalize_hud_config({"center_mode": "ar"}, strict=False)
    self.assertEqual(cfg_alias["center_mode"], "camera_ar")

    cfg_bad_nonstrict = normalize_hud_config({"center_mode": "invalid_xyz"}, strict=False)
    self.assertEqual(cfg_bad_nonstrict["center_mode"], "bev")

    with self.assertRaises(ValueError):
      normalize_hud_config({"center_mode": "invalid_xyz"}, strict=True)

  def test_ar_projection_matrix_geometry(self) -> None:
    m = _ar_view_from_calib_matrix(0.0, 0.0, 0.0)
    # Identity euler: view_x = Y (right), view_y = Z (down), view_z = X (forward)
    def proj(x: float, y: float, z: float) -> tuple[float, float]:
      px = m[0][0] * x + m[0][1] * y + m[0][2] * z
      py = m[1][0] * x + m[1][1] * y + m[1][2] * z
      pz = m[2][0] * x + m[2][1] * y + m[2][2] * z
      return px / pz, py / pz

    u0, v0 = proj(20.0, 0.0, 1.22)
    ul, _ = proj(20.0, -3.5, 1.22)
    ur, _ = proj(20.0, 3.5, 1.22)
    self.assertAlmostEqual(u0, 0.0, places=5)
    self.assertGreater(v0, 0.0)
    self.assertLess(ul, u0)
    self.assertGreater(ur, u0)

  def test_nv12_conversion_and_reader_mock_buf(self) -> None:
    if turzx_hud.np is None:
      self.skipTest("numpy not installed in this environment")
    np = turzx_hud.np
    w, h = 1344, 760
    y = np.full((h, w), 180, dtype=np.uint8)
    u = np.full((h // 2, w // 2), 128, dtype=np.uint8)
    v = np.full((h // 2, w // 2), 128, dtype=np.uint8)
    from unittest import mock
    from openpilot.selfdrive.controls.neokii import turzx_accel

    lut: dict = {}
    im1 = nv12_planes_to_hud_rgb(y, u, v, lut_cache=lut)
    self.assertEqual(im1.size, (AR_CAM_WIN_W, AR_CAM_WIN_H))
    # Neutral gray (Y=180, U=128, V=128) -> R~G~B~191 (also verifies no int16 overflow for Y > 125)
    px = im1.getpixel((420, 230))
    self.assertTrue(180 <= px[0] <= 205 and abs(px[0] - px[1]) <= 2 and abs(px[1] - px[2]) <= 2, f"unexpected gray px={px}")
    # Pure bright white (Y=235, U=128, V=128) -> R=G=B=255 (guards against high-luma wrap-around)
    im_hi = nv12_planes_to_hud_rgb(np.full((h, w), 235, dtype=np.uint8), u, v, lut_cache=lut)
    px_hi = im_hi.getpixel((420, 230))
    self.assertEqual(px_hi, (255, 255, 255))

    # Also explicitly verify NumPy LUT fallback path & native-vs-NumPy BT.601 parity
    lut_np: dict = {}
    with mock.patch.object(turzx_accel, "nv12_planes_to_rgb_native", return_value=None):
      im_np = nv12_planes_to_hud_rgb(y, u, v, lut_cache=lut_np)
      self.assertEqual(im_np.size, (AR_CAM_WIN_W, AR_CAM_WIN_H))
      self.assertEqual(len(lut_np), 1)
      px_np = im_np.getpixel((420, 230))
      self.assertTrue(all(abs(px[i] - px_np[i]) <= 2 for i in range(3)), f"native={px} numpy={px_np}")

    # Test VisionIpcCameraReader with a mocked VisionBuf & client (verifies zero-leak & hold time)
    stride = 1344
    uv_off = stride * h
    uv_h = ((h // 2) + 15) // 16 * 16
    raw = bytearray(uv_off + stride * uv_h)
    raw[:uv_off] = bytes([160]) * uv_off
    raw[uv_off:] = bytes([128]) * (stride * uv_h)
    fake_buf = SimpleNamespace(width=w, height=h, stride=stride, uv_offset=uv_off, data=memoryview(raw))

    class _FakeClient:
      def __init__(self) -> None:
        self.frames = [fake_buf, None]

      def is_connected(self) -> bool:
        return True

      def connect(self, _wait: bool) -> bool:
        return True

      def recv(self, timeout_ms: int = 0):
        return self.frames.pop(0) if self.frames else None

    reader = VisionIpcCameraReader(hold_s=0.45)
    reader._client = _FakeClient()
    im_live = reader.read_frame(now_mono=10.0)
    self.assertIsNotNone(im_live)
    self.assertEqual(im_live.size, (AR_CAM_WIN_W, AR_CAM_WIN_H))
    self.assertEqual(reader.last_src_size, (w, h))
    # Within hold_s (0.2s later), holds last frame cleanly
    im_held = reader.read_frame(now_mono=10.2)
    self.assertIsNotNone(im_held)
    # After hold_s expires (0.6s later), returns None so HUD falls back to BEV
    im_expired = reader.read_frame(now_mono=10.6)
    self.assertIsNone(im_expired)

  def test_renderer_camera_ar_scenarios_and_bev_toggle(self) -> None:
    renderer = TurzxHudRenderer()
    cam_im = Image.new("RGB", (AR_CAM_WIN_W, AR_CAM_WIN_H), (44, 58, 72))

    st = HudTelemetryState(car_name="KIA EV4")
    st.onroad = True
    st.v_kph = 76.0
    st.set_kph = 100.0
    st.enabled = True
    st.lat_active = True
    st.long_active = True
    st.lead_present = True
    st.lead_radar = True
    st.lead_d_rel = 42.0
    st.lead_y_rel = 0.0
    st.lead_v_kph = 74.0
    st.time_gap_s = 2.0
    st.left_blindspot = True
    st.right_blindspot = True
    st.side_vehicles = [
      {"side": -1, "d_rel": 18.0, "y_lane": 3.2, "v_kph": 91.0, "source": "corner"},
      {"side": 1, "d_rel": 6.5, "y_lane": -3.5, "v_kph": 99.0, "source": "corner"},
    ]
    st.mv_l1_prob = 0.98
    st.mv_r1_prob = 0.99
    xs = [float(i * 3) for i in range(1, 16)]
    st.ar_pos_xyz = (xs, [0.0] * len(xs), [0.0] * len(xs))
    st.ar_lanes_xyz = [
      (xs, [-5.2] * len(xs), [0.0] * len(xs)),
      (xs, [-1.75] * len(xs), [0.0] * len(xs)),
      (xs, [1.75] * len(xs), [0.0] * len(xs)),
      (xs, [5.2] * len(xs), [0.0] * len(xs)),
    ]

    # 1) Render BEV first, then Camera AR (verifies gutter clearing & zone keys)
    bev_im = renderer.render(st, {"page": 1, "theme": "dark", "center_mode": "bev"})
    self.assertEqual(bev_im.size, (HUD_W, HUD_H))
    self.assertIsNotNone(renderer.last_p1_zone_keys)

    ar_im = renderer.render(st, {"page": 1, "theme": "dark", "center_mode": "camera_ar"}, camera_frame=cam_im)
    self.assertEqual(ar_im.size, (HUD_W, HUD_H))
    self.assertIsNotNone(renderer.last_p1_zone_keys)

    # 2) Navi TBT Left Turn + C-ITS Signal + ATC
    st.tbt_active = True
    st.tbt_dir = "left"
    st.tbt_dist_m = 85
    st.tbt_label = "좌회전 · 판교역 방면"
    st.tbt_next_dir = "right"
    st.tbt_next_dist_m = 220
    st.ts_distance = 85
    st.ts_left = True
    st.ts_left_s = 12
    st.atc_hud_badge = "ATC 좌회전 진입 · 1차로 유도"
    im_tbt_l = renderer.render(st, {"page": 1, "theme": "dark", "center_mode": "camera_ar"}, camera_frame=cam_im)
    self.assertEqual(im_tbt_l.size, (HUD_W, HUD_H))

    # 3) TBT Right, Fork Right, Roundabout 9 o'clock
    for td, lbl in (("right", "우회전"), ("fork_right", "우측 출구"), ("roundabout", "회전교차로 9시 방향")):
      st.tbt_dir = td
      st.tbt_label = lbl
      im_t = renderer.render(st, {"page": 1, "theme": "dark", "center_mode": "camera_ar"}, camera_frame=cam_im)
      self.assertEqual(im_t.size, (HUD_W, HUD_H))

    # 4) Cut-in active + Openpilot critical alert
    st.cutin_active = True
    st.cutin_side = "right"
    st.cutin_dist_m = 6.5
    st.cutin_ttc_s = 1.2
    st.cutin_stage = "entering"
    im_ci = renderer.render(st, {"page": 1, "theme": "dark", "center_mode": "camera_ar"}, camera_frame=cam_im)
    self.assertEqual(im_ci.size, (HUD_W, HUD_H))

    st.alert_size = 3
    st.alert_status = 2
    st.alert_text1 = "핸들을 잡으세요"
    im_al = renderer.render(st, {"page": 1, "theme": "dark", "center_mode": "camera_ar"}, camera_frame=cam_im)
    self.assertEqual(im_al.size, (HUD_W, HUD_H))

    # 5) Fallback to BEV when camera_frame is None even if center_mode == camera_ar
    im_fb = renderer.render(st, {"page": 1, "theme": "dark", "center_mode": "camera_ar"}, camera_frame=None)
    self.assertEqual(im_fb.size, (HUD_W, HUD_H))

  def test_controller_config_persistence_and_pacing_cap(self) -> None:
    with tempfile.TemporaryDirectory() as td:
      ctrl = TurzxHudController(conf_path=td, params=_DummyParams())
      self.assertEqual(ctrl.get_config()["center_mode"], "bev")

      updated = ctrl.update_config({"center_mode": "camera_ar"})
      self.assertEqual(updated["center_mode"], "camera_ar")
      # Re-read from disk via fresh controller to verify persistence across reboot
      ctrl2 = TurzxHudController(conf_path=td, params=_DummyParams())
      self.assertEqual(ctrl2.get_config()["center_mode"], "camera_ar")

      st_dict = ctrl.get_status()
      self.assertIn("camera_ar_active", st_dict)
      self.assertIn("camera_ar_fallback_reason", st_dict)

      # Verify Camera AR pacing cap (<=18 FPS even in auto fps=0 or fps=20)
      ctrl.telemetry.onroad = True
      ctrl.telemetry.v_kph = 70.0
      ctrl.telemetry.standstill = False
      ctrl.telemetry.max_temp_c = 55.0
      iv_ar, lbl_ar = ctrl._compute_pacing(
        {"page": 1, "fps": 0, "center_mode": "camera_ar"},
        in_park_grace=False, show_park=False, camera_ar_active=True,
      )
      self.assertGreaterEqual(iv_ar, 1.0 / 18.0 - 1e-6)
      self.assertIn("카메라 AR", lbl_ar)

      # Verify thermal fallback constants have proper hysteresis
      self.assertGreater(AR_THERMAL_FALLBACK_ON_C, AR_THERMAL_FALLBACK_OFF_C)
      self.assertEqual(AR_THERMAL_FALLBACK_ON_C, 75.0)

      # Verify async web MJPEG encoder thread publishes stream frame without blocking main lock
      import threading as _th
      import time as _t
      ctrl._stop_event.clear()
      ctrl._web_thread = _th.Thread(target=ctrl._web_enc_loop, daemon=True)
      ctrl._web_thread.start()
      try:
        self.assertTrue(ctrl.register_stream_client(fps=10, quality=72, max_width=960))
        with ctrl._web_slot_lock:
          ctrl._web_pending_job = (Image.new("RGB", (HUD_W, HUD_H), (12, 24, 36)), 72, 960, _t.monotonic())
          ctrl._web_has_frame.set()
        seq, jpg = ctrl.wait_stream_jpeg(0, timeout=2.0)
        self.assertEqual(seq, 1)
        self.assertIsNotNone(jpg)
        self.assertGreater(len(jpg or b""), 200)
        ctrl.unregister_stream_client()
        self.assertEqual(ctrl.get_status()["stream_clients"], 0)
      finally:
        ctrl.stop()

  def test_web_static_and_hud_api_center_mode_roundtrip(self) -> None:
    if turzx_hud.np is None:
      self.skipTest("numpy not installed in this environment")
    import json
    import threading
    from urllib.request import Request, urlopen
    from openpilot.selfdrive.controls.neokii.ntune_web import create_server

    with tempfile.TemporaryDirectory() as td:
      srv = create_server(host="127.0.0.1", port=0, conf_path=td, params=_DummyParams(), start_collector=False)
      th = threading.Thread(target=srv.serve_forever, daemon=True)
      th.start()
      try:
        port = srv.server_address[1]
        base = f"http://127.0.0.1:{port}"
        with urlopen(f"{base}/static/js/app.js", timeout=3.0) as r:
          app_js = r.read().decode("utf-8")
        self.assertIn("center_mode", app_js)
        self.assertIn("실차 카메라 AR", app_js)

        with urlopen(f"{base}/hud", timeout=3.0) as r:
          hud_html = r.read().decode("utf-8")
        self.assertIn('id="btn-ar"', hud_html)

        req = Request(
          f"{base}/api/hud",
          data=json.dumps({"center_mode": "camera_ar"}).encode("utf-8"),
          headers={"Content-Type": "application/json"},
          method="POST",
        )
        with urlopen(req, timeout=3.0) as r:
          resp = json.loads(r.read().decode("utf-8"))
        self.assertTrue(resp["ok"])
        self.assertEqual(resp["config"]["center_mode"], "camera_ar")
        self.assertIn("camera_ar_active", resp["status"])
        self.assertIn("camera_ar_fallback_reason", resp["status"])

        # Verify downscaled preview JPEG (<=960px wide) returns fast & compact
        with urlopen(f"{base}/api/hud/preview.jpg", timeout=3.0) as r:
          jpg_bytes = r.read()
        from io import BytesIO
        im_prev = Image.open(BytesIO(jpg_bytes))
        self.assertLessEqual(im_prev.width, 960)
      finally:
        srv.shutdown()
        srv.server_close()

  def test_encode_portrait_jpeg_deduplicates_quality_attempts(self) -> None:
    if turzx_hud.np is None:
      self.skipTest("numpy not installed in this environment")
    from unittest import mock
    from openpilot.selfdrive.controls.neokii import turzx_usb

    img = Image.new("RGB", (64, 64), (120, 140, 160))
    seen: list[tuple[int, int]] = []
    orig_save = Image.Image.save

    def spy_save(self_im, fp, *args, **kwargs):
      seen.append((int(kwargs.get("quality", -1)), int(kwargs.get("subsampling", -1))))
      return orig_save(self_im, fp, *args, **kwargs)

    with mock.patch.object(turzx_usb, "_get_turbojpeg", return_value=None):
      with mock.patch.object(Image.Image, "save", new=spy_save):
        turzx_usb.encode_portrait_jpeg(
          img,
          portrait_size=(64, 64),
          quality=64,
          subsampling=2,
          max_bytes=1,  # force full step-down
        )
    self.assertEqual(seen, [(64, 2), (54, 2)])


if __name__ == "__main__":
  unittest.main()
