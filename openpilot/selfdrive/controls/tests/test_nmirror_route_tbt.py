#!/usr/bin/env python3
from __future__ import annotations

import json
import socket
import struct
import threading
import time
import unittest
from unittest.mock import patch

from PIL import Image

from openpilot.selfdrive.controls.neokii import navi_controller as nc
from openpilot.selfdrive.controls.neokii.atc_controller import Ev4AtcController
from openpilot.selfdrive.controls.neokii.turzx_hud import (
  AR_CAM_WIN_H,
  AR_CAM_WIN_W,
  HudTelemetryState,
  TurzxHudRenderer,
)


def _send_tcp_frame(port: int, msg_type: int, payload: bytes) -> None:
  frame = struct.pack(">II", len(payload) + 4, msg_type) + payload
  with socket.create_connection(("127.0.0.1", port), timeout=2.0) as s:
    s.sendall(frame)


class _LightweightNaviServer:
  """Minimal stand-in sharing NaviServer's route ingestion methods without spawning background daemons."""

  def __init__(self) -> None:
    self.lock = threading.Lock()
    self.nmirror_tbt = None
    self.nmirror_tbt_updated = 0.0
    self.route_listening = False
    self.route_rx_packets = 0
    self.route_rx_errors = 0
    self.route_remote_ip = ""
    self.route_last_rx_mono = 0.0
    self.route_last_raw_keys: list[str] = []
    self.route_last_raw_preview = ""
    self.route_last_error_msg = ""
    self.route_coords_count = 0
    self._route_pm = False  # disable cereal PubMaster in unit test

  _ensure_route_pm = nc.NaviServer._ensure_route_pm
  ingest_route_coords = nc.NaviServer.ingest_route_coords
  ingest_route_instruction = nc.NaviServer.ingest_route_instruction


class TestNmirrorRouteTbtBridge(unittest.TestCase):
  def test_extract_nmirror_route_tbt_all_formats(self) -> None:
    # 1) Numeric Tmap/Kakao code + Korean destination + allManeuvers next turn
    t1 = nc.extract_nmirror_route_tbt({
      "maneuverDistance": 85.4,
      "maneuverPrimaryText": "판교역 방면",
      "type": 12,
      "maneuvers": [
        {"distance": 85.4, "type": "turn", "modifier": "left"},
        {"distance": 240.0, "type": "turn", "modifier": "right"},
      ],
    })
    self.assertIsNotNone(t1)
    assert t1 is not None
    self.assertTrue(t1["active"])
    self.assertEqual(t1["source"], "nmirror")
    self.assertEqual(t1["dir"], "left")
    self.assertEqual(t1["dist_m"], 85)
    self.assertIn("판교역 방면", t1["label"])
    self.assertEqual(t1["next_dir"], "right")
    self.assertEqual(t1["next_dist_m"], 240)

    # 2) Mapbox / Android Auto string type + modifier (highway off ramp)
    t2 = nc.extract_nmirror_route_tbt({
      "maneuverDistance": 320,
      "maneuverType": "off ramp",
      "maneuverModifier": "slight right",
      "maneuverPrimaryText": "수원신갈 IC",
    })
    self.assertIsNotNone(t2)
    assert t2 is not None
    self.assertEqual(t2["dir"], "fork_right")
    self.assertEqual(t2["dist_m"], 320)
    self.assertIn("수원신갈 IC", t2["label"])

    # 3) Roundabout with Korean clock exit hint
    t3 = nc.extract_nmirror_route_tbt({
      "maneuverDistance": 110,
      "maneuverType": "roundabout",
      "maneuverPrimaryText": "9시 방향 회전교차로",
    })
    self.assertIsNotNone(t3)
    assert t3 is not None
    self.assertEqual(t3["dir"], "rotary_9")

    # 4) Korean text fallback without type/modifier
    t4 = nc.extract_nmirror_route_tbt({
      "maneuverDistance": 60,
      "maneuverPrimaryText": "분당수서로 우회전",
    })
    self.assertIsNotNone(t4)
    assert t4 is not None
    self.assertEqual(t4["dir"], "right")
    self.assertEqual(t4["dist_m"], 60)

    # 5) Zero distance deactivates cleanly
    t5 = nc.extract_nmirror_route_tbt({
      "maneuverDistance": 0,
      "maneuverPrimaryText": "좌회전",
      "type": 12,
    })
    self.assertIsNotNone(t5)
    assert t5 is not None
    self.assertFalse(t5["active"])

  def test_tcp_2845_binary_framing_route_and_instruction_roundtrip(self) -> None:
    srv = _LightweightNaviServer()
    tcp = nc.start_route_tcp_server(srv, host="127.0.0.1", port=0)  # type: ignore[arg-type]
    self.assertIsNotNone(tcp)
    assert tcp is not None
    port = tcp.server_address[1]
    try:
      self.assertTrue(srv.route_listening)

      # Send type=0 binary route coordinates (2 lat/lon pairs)
      coord_bytes = struct.pack(">ffff", 37.3948, 127.1112, 37.3960, 127.1125)
      _send_tcp_frame(port, 0, coord_bytes)
      for _ in range(30):
        if srv.route_rx_packets >= 1:
          break
        time.sleep(0.02)
      self.assertEqual(srv.route_coords_count, 2)
      self.assertEqual(srv.route_remote_ip, "127.0.0.1")

      # Send type=1 nMirrorOS instruction JSON
      payload = json.dumps({
        "maneuverDistance": 95,
        "maneuverPrimaryText": "정자역 방면",
        "type": "turn",
        "modifier": "left",
        "maneuvers": [
          {"distance": 95, "type": "turn", "modifier": "left"},
          {"distance": 180, "type": "turn", "modifier": "right"},
        ],
      }, ensure_ascii=False).encode("utf-8")
      _send_tcp_frame(port, 1, payload)
      for _ in range(30):
        if srv.nmirror_tbt is not None:
          break
        time.sleep(0.02)
      self.assertIsNotNone(srv.nmirror_tbt)
      assert srv.nmirror_tbt is not None
      self.assertEqual(srv.nmirror_tbt["source"], "nmirror")
      self.assertEqual(srv.nmirror_tbt["dir"], "left")
      self.assertEqual(srv.nmirror_tbt["dist_m"], 95)
      self.assertEqual(srv.nmirror_tbt["next_dir"], "right")
      self.assertIn("maneuverDistance", srv.route_last_raw_keys)

      # Send type=0 empty route -> cancels active TBT cleanly
      _send_tcp_frame(port, 0, b"")
      for _ in range(30):
        if srv.route_coords_count == 0 and srv.nmirror_tbt is None:
          break
        time.sleep(0.02)
      self.assertEqual(srv.route_coords_count, 0)
      self.assertIsNone(srv.nmirror_tbt)
      self.assertEqual(srv.route_rx_errors, 0)
    finally:
      tcp.shutdown()
      tcp.server_close()

  def test_hud_camera_ar_and_atc_consume_nmirror_tbt_as_priority1(self) -> None:
    nda_status = {
      "active": 1,
      "protocol": "nda",
      "route_listening": True,
      "route_rx_packets": 12,
      "route_remote_ip": "172.168.1.50",
      "is_highway": False,
      "tbt": {
        "active": True,
        "dir": "left",
        "dist_m": 65,
        "label": "판교역 방면 · 좌회전",
        "next_dir": "right",
        "next_dist_m": 210,
        "source": "nmirror",
      },
    }

    # 1) HudTelemetryState + TurzxHudRenderer Camera AR
    st = HudTelemetryState()
    st.onroad = True
    st.engaged = True
    st.lat_active = True
    st.v_kph = 32.0
    st.apply_navi_tbt(nda_status)
    self.assertTrue(st.tbt_active)
    self.assertEqual(st.tbt_source, "nmirror")
    self.assertEqual(st.tbt_dir, "left")
    self.assertEqual(st.tbt_dist_m, 65)
    self.assertEqual(st.tbt_next_dir, "right")
    self.assertEqual(st.tbt_next_dist_m, 210)

    renderer = TurzxHudRenderer()
    cam = Image.new("RGB", (AR_CAM_WIN_W, AR_CAM_WIN_H), (42, 52, 66))
    im = renderer.render(st, {"page": 1, "theme": "dark", "center_mode": "camera_ar"}, camera_frame=cam)
    self.assertEqual(im.size, (1920, 462))

    # 2) Ev4AtcController._resolve_tbt accepts nMirrorOS as Priority 1 over Stock 0x2A3
    atc = Ev4AtcController()
    active, src, tdir, dist_m, lbl, *_ = atc._resolve_tbt(
      nda_shm=nda_status,
      ev4_shm={"tbt": {"active": True, "direction": "right", "dist_m": 200.0, "label": "우회전", "mode": "stock"}},
      v_ego=9.0,
      dt=0.1,
    )
    self.assertTrue(active)
    self.assertEqual(src, "nmirror")
    self.assertEqual(tdir, "left")
    self.assertAlmostEqual(dist_m, 65.0, places=1)
    self.assertIn("판교역 방면", lbl)


if __name__ == "__main__":
  unittest.main()
