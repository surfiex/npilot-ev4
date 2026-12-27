#!/usr/bin/env python3
"""End-to-end unit & live RFC 6455 loopback tests for CarrotNavi v2 (TCP 7714) integration."""
from __future__ import annotations

import base64
import json
import math
import os
import re
import socket
import struct
import sys
import threading
import time
import types
import unittest
from types import SimpleNamespace

# Allow running on desktop hosts without numpy/cereal installed (comma4 AGNOS always uses real packages)
try:
  import numpy  # noqa: F401
except ImportError:
  _np = types.ModuleType("numpy")
  _np.pi = math.pi  # type: ignore[attr-defined]
  _np.float32 = float  # type: ignore[attr-defined]
  _np.array = lambda xs, dtype=None: list(xs)  # type: ignore[attr-defined]
  _np.clip = lambda x, lo, hi: max(lo, min(hi, x))  # type: ignore[attr-defined]
  _np.mean = lambda xs: (sum(xs) / len(xs)) if xs else 0.0  # type: ignore[attr-defined]
  sys.modules["numpy"] = _np

from openpilot.selfdrive.controls.neokii import carrot_navi_v2 as v2
from openpilot.selfdrive.controls.neokii.atc_controller import (
  ATC_MODE_HIGHWAY,
  Ev4AtcController,
  resolve_tmap_lane_target,
)


def _ws_client_connect(host: str, port: int, path: str) -> socket.socket:
  sock = socket.create_connection((host, port), timeout=3.0)
  sock.settimeout(3.0)
  key = base64.b64encode(os.urandom(16)).decode("ascii")
  req = (
    f"GET {path} HTTP/1.1\r\n"
    f"Host: {host}:{port}\r\n"
    "Upgrade: websocket\r\n"
    "Connection: Upgrade\r\n"
    f"Sec-WebSocket-Key: {key}\r\n"
    "Sec-WebSocket-Version: 13\r\n\r\n"
  )
  sock.sendall(req.encode("ascii"))
  buf = bytearray()
  while b"\r\n\r\n" not in buf:
    ch = sock.recv(4096)
    if not ch:
      raise EOFError("handshake EOF")
    buf.extend(ch)
  head = bytes(buf[:buf.find(b"\r\n\r\n")]).decode("latin-1")
  assert " 101 " in head, f"unexpected handshake: {head}"
  expected_accept = v2.ws_accept_key(key)
  assert expected_accept in head, "Sec-WebSocket-Accept mismatch"
  return sock


def _ws_client_send_masked(sock: socket.socket, opcode: int, payload: bytes) -> None:
  mask = os.urandom(4)
  b0 = 0x80 | (opcode & 0x0F)
  n = len(payload)
  if n <= 125:
    hdr = struct.pack("!BB", b0, 0x80 | n)
  elif n <= 65535:
    hdr = struct.pack("!BBH", b0, 0x80 | 126, n)
  else:
    hdr = struct.pack("!BBQ", b0, 0x80 | 127, n)
  masked = bytes(payload[i] ^ mask[i & 3] for i in range(n))
  sock.sendall(hdr + mask + masked)


def _ws_client_send_json(sock: socket.socket, obj: dict) -> None:
  raw = json.dumps(obj, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
  _ws_client_send_masked(sock, 0x01, raw)


def _make_item_update(
  sid: str,
  name: str,
  seq: int,
  value: object,
  *,
  present: bool = True,
  reason: str | None = None,
) -> dict:
  now_ms = int(time.time() * 1000)
  msg = {
    "type": "item_update",
    "protocol_version": 2,
    "session_id": sid,
    "manifest_revision": 1,
    "schema_version": 1,
    "kind": "json",
    "name": name,
    "stream_handle": v2.CATALOG_HANDLE_BY_KEY[("json", name)],
    "sequence": seq,
    "source_timestamp_ms": now_ms,
    "sent_at_ms": now_ms + 5,
    "present": present,
    "value": value if present else None,
  }
  if not present:
    msg["reason"] = reason or "source_absent"
  return msg


def _make_curved_polyline(lat0: float = 37.4000, lon0: float = 127.1000) -> list[dict]:
  """Generate a realistic 220 m north straight -> sharp 90 deg right turn -> 120 m east route."""
  m_lat = 111_132.92
  m_lon = 111_412.84 * math.cos(math.radians(lat0))
  pts_xy: list[tuple[float, float]] = []
  # Straight north 0..100 m
  for y in range(0, 100, 10):
    pts_xy.append((0.0, float(y)))
  # Quarter-circle right turn of radius 28 m centered at (28, 100)
  r = 28.0
  for deg in range(0, 95, 10):
    rad = math.radians(deg)
    x = r - r * math.cos(rad)
    y = 100.0 + r * math.sin(rad)
    pts_xy.append((x, y))
  # Straight east after turn
  for dx in range(10, 110, 10):
    pts_xy.append((r + float(dx), 100.0 + r))
  return [{"lat": lat0 + y / m_lat, "lon": lon0 + x / m_lon} for x, y in pts_xy]


class TestCarrotNaviV2(unittest.TestCase):
  def test_manifest_matches_apk_sanitize_rules(self) -> None:
    manifest = v2.build_v2_manifest("0123456789abcdef", revision=1)
    self.assertEqual(manifest["type"], "subscription_manifest")
    self.assertEqual(manifest["protocol_version"], 2)
    self.assertRegex(manifest["session_id"], re.compile(r"^[A-Za-z0-9_-]{8,64}$"))
    self.assertEqual(len(manifest["streams"]), 28)

    handles = set()
    keys = set()
    enabled_names = set()
    crossroad_themes = set()
    for s in manifest["streams"]:
      self.assertEqual(s["schema_version"], 1)
      handles.add(s["stream_handle"])
      keys.add((s["kind"], s["name"]))
      if s["enabled"]:
        self.assertEqual(s["kind"], "json")
        enabled_names.add(s["name"])
      else:
        if s["kind"] == "image" and s["name"].startswith("crossroad_"):
          crossroad_themes.add(s["params"]["theme"])

    self.assertEqual(len(handles), 28)
    self.assertEqual(keys, v2.CATALOG_SET)
    self.assertEqual(enabled_names, v2.DEFAULT_ENABLED_JSON_NAMES)
    # CarrotV2Protocol requires both crossroad image entries to share one theme even when disabled
    self.assertEqual(crossroad_themes, {"auto"})

  def test_speed_bump_bug_immune_regardless_of_update_order(self) -> None:
    state = v2.CarrotNaviV2State()
    fake_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
      sid, _ = state.start_session(fake_sock, "11.8.4.4075", "192.168.1.50")

      # 1) Speed bump arrives BEFORE lane_current -> road_category is None (NOT 0!) -> bump MUST pass
      ok = state.ingest_item_update(
        path_kind="json", path_session_id=sid, path_name="speed",
        msg=_make_item_update(sid, "speed", 1, {
          "current_kph": 35,
          "road_limit_kph": 30,
          "sdi": {"type": 22, "distance_m": 93},
        }),
      )
      self.assertTrue(ok)
      snap = state.snapshot()
      self.assertEqual(snap["road_limit"]["cam_type"], 22)
      self.assertEqual(snap["road_limit"]["cam_limit_speed_left_dist"], 93.0)
      self.assertFalse(snap["road_limit"]["is_highway"])

      # 2) lane_current updates to highway (road_category=0) WITHOUT new speed packet -> bump immediately suppressed
      ok = state.ingest_item_update(
        path_kind="json", path_session_id=sid, path_name="lane_current",
        msg=_make_item_update(sid, "lane_current", 1, {
          "count": 3, "road_category": 0,
          "turn_info": [8, 8, 8], "available": [8, 8, 8], "etc_info": [0, 0, 0],
        }),
      )
      self.assertTrue(ok)
      snap = state.snapshot()
      self.assertTrue(snap["road_limit"]["is_highway"])
      self.assertEqual(snap["road_limit"]["cam_type"], 0)

      # 3) lane_current updates to ordinary road (road_category=8) WITHOUT new speed packet -> bump immediately restored
      ok = state.ingest_item_update(
        path_kind="json", path_session_id=sid, path_name="lane_current",
        msg=_make_item_update(sid, "lane_current", 2, {
          "count": 2, "road_category": 8,
          "turn_info": [8, 8], "available": [8, 8], "etc_info": [0, 0],
        }),
      )
      self.assertTrue(ok)
      snap = state.snapshot()
      self.assertFalse(snap["road_limit"]["is_highway"])
      self.assertEqual(snap["road_limit"]["cam_type"], 22)

      # 4) Distant fixed camera (750 m) + close secondary speed bump (85 m) -> close bump wins!
      ok = state.ingest_item_update(
        path_kind="json", path_session_id=sid, path_name="speed",
        msg=_make_item_update(sid, "speed", 2, {
          "current_kph": 45,
          "road_limit_kph": 50,
          "sdi": {"type": 1, "speed_limit_kph": 50, "distance_m": 750},
          "sdi_secondary": {"type": 22, "distance_m": 85},
        }),
      )
      self.assertTrue(ok)
      snap = state.snapshot()
      self.assertEqual(snap["road_limit"]["cam_type"], 22)
      self.assertEqual(snap["road_limit"]["cam_limit_speed_left_dist"], 85.0)
    finally:
      fake_sock.close()

  def test_live_tcp_7714_ws_handshake_and_all_6_features_roundtrip(self) -> None:
    state = v2.CarrotNaviV2State()
    stop_ev = threading.Event()
    srv = v2.start_carrot_navi_v2_server(state, host="127.0.0.1", port=0, stop_event=stop_ev)
    self.assertIsNotNone(srv)
    assert srv is not None
    port = srv.server_address[1]
    sockets: list[socket.socket] = []

    try:
      self.assertTrue(state.listening)

      # 1) Control WS connect + requirements_query -> subscription_manifest
      ctrl = _ws_client_connect("127.0.0.1", port, "/api/navi/ws/v2/control/11.8.4.4075")
      sockets.append(ctrl)
      _ws_client_send_json(ctrl, {
        "type": "requirements_query",
        "protocol_version": 2,
        "timestamp_ms": int(time.time() * 1000),
        "app_version": "11.8.4.4075",
        "catalog_revision": 1,
      })
      op, raw_manifest = v2.ws_read_message(ctrl)
      self.assertEqual(op, 0x01)
      manifest = json.loads(raw_manifest.decode("utf-8"))
      self.assertEqual(manifest["type"], "subscription_manifest")
      sid = manifest["session_id"]
      self.assertEqual(len(manifest["streams"]), 28)

      # Verify Ping -> Pong on control socket
      _ws_client_send_masked(ctrl, 0x09, b"hb1")
      op_p, pl_p = v2.ws_read_message(ctrl)
      self.assertEqual(op_p, 0x0A)
      self.assertEqual(pl_p, b"hb1")

      # 2) Open item WebSockets and push all 6 navigation features
      item_socks: dict[str, socket.socket] = {}
      for name in (
        "vehicle", "guidance_current", "guidance_next",
        "lane_current", "speed", "traffic_signal", "route", "navigation_status",
      ):
        s = _ws_client_connect("127.0.0.1", port, f"/api/navi/ws/v2/json/{sid}/{name}")
        sockets.append(s)
        item_socks[name] = s

      _ws_client_send_json(item_socks["navigation_status"], _make_item_update(sid, "navigation_status", 1, {
        "mode": "guiding", "guidance_active": True, "off_route": False, "route_present": True,
      }))
      _ws_client_send_json(item_socks["vehicle"], _make_item_update(sid, "vehicle", 1, {
        "lat": 37.4000, "lon": 127.1000, "heading_deg": 0.0, "speed_kph": 82, "road_name": "경부고속도로",
      }))
      _ws_client_send_json(item_socks["guidance_current"], _make_item_update(sid, "guidance_current", 1, {
        "turn_type": 101, "distance_m": 650, "near_direction": "판교IC", "far_direction": "분당",
        "point": {"lat": 37.4058, "lon": 127.1000},
      }))
      _ws_client_send_json(item_socks["guidance_next"], _make_item_update(sid, "guidance_next", 1, {
        "turn_type": 12, "distance_m": 280, "near_direction": "정자역",
      }))
      _ws_client_send_json(item_socks["lane_current"], _make_item_update(sid, "lane_current", 1, {
        "count": 4, "distance_m": 650, "visible": True, "road_category": 0,
        "turn_info": [8, 8, 24, 16], "available": [0, 0, 16, 16], "etc_info": [0, 0, 128, 128],
      }))
      _ws_client_send_json(item_socks["speed"], _make_item_update(sid, "speed", 1, {
        "current_kph": 82,
        "road_limit_kph": 100,
        "sdi": {"type": 75, "speed_limit_kph": 100, "distance_m": 340, "point": {"lat": 37.403, "lon": 127.100}},
        "section": {
          "active": True, "speed_limit_kph": 100, "average_kph": 92.4,
          "remaining_distance_m": 1850.0, "remaining_time_sec": 72,
          "suspended": False, "off_route": False,
        },
      }))
      _ws_client_send_json(item_socks["traffic_signal"], _make_item_update(sid, "traffic_signal", 1, {
        "visible": True, "distance_m": 115,
        "lights": {
          "red": {"on": True, "remain_sec": 18},
          "green": {"on": False, "remain_sec": 0},
          "left": {"on": False, "remain_sec": 0},
        },
      }))
      _ws_client_send_json(item_socks["route"], _make_item_update(sid, "route", 1, {
        "remain_distance_m": 5400, "remain_time_sec": 310,
        "polyline": _make_curved_polyline(),
      }))

      for _ in range(50):
        snap = state.snapshot()
        if snap["rx_packets"] >= 8:
          break
        time.sleep(0.02)

      snap = state.snapshot()
      self.assertTrue(snap["connected"])
      self.assertEqual(snap["app_version"], "11.8.4.4075")
      self.assertGreaterEqual(snap["rx_packets"], 8)

      # Feature 1: Current + Next TBT
      self.assertIsNotNone(snap["tbt"])
      self.assertEqual(snap["tbt"]["source"], "carrotnavi_v2")
      self.assertEqual(snap["tbt"]["dir"], "fork_right")
      self.assertEqual(snap["tbt"]["dist_m"], 650)
      self.assertEqual(snap["tbt"]["label"], "판교IC (분당)")
      self.assertEqual(snap["tbt"]["next_dir"], "left")
      self.assertEqual(snap["tbt"]["next_dist_m"], 280)

      # Feature 2: Per-lane recommendation
      lg = snap["lane_guidance"]
      self.assertTrue(lg["active"])
      self.assertEqual(lg["count"], 4)
      self.assertEqual(lg["road_category"], 0)
      self.assertTrue(lg["is_highway"])
      self.assertEqual(lg["recommended_lanes"], [3, 4])
      self.assertEqual(lg["available_lanes"], [3, 4])

      # Feature 3: Speed limit + Rear camera + Section speed
      rl = snap["road_limit"]
      self.assertEqual(rl["road_limit_speed"], 100)
      self.assertEqual(rl["cam_type"], 75)
      self.assertEqual(rl["cam_limit_speed"], 100)
      self.assertEqual(rl["cam_limit_speed_left_dist"], 340.0)
      self.assertEqual(rl["cam_rear_hold_dist"], 100.0)
      self.assertEqual(rl["section_limit_speed"], 100)
      self.assertEqual(rl["section_left_dist"], 1850)
      self.assertEqual(rl["section_avg_speed"], 92)
      self.assertTrue(rl["section_adjust_speed"])

      # Feature 4: C-ITS traffic signal
      ts = snap["traffic_signal"]
      self.assertTrue(ts["isRedLightOn"])
      self.assertEqual(ts["redLightRemainTime"], 18)
      self.assertEqual(ts["distance"], 115)

      # Feature 5: Route polyline curvature speed preview
      rc = snap["route_curve"]
      self.assertTrue(rc["active"])
      self.assertLess(rc["target_speed_kph"], 80.0)
      self.assertGreaterEqual(rc["target_speed_kph"], 20.0)
      self.assertGreater(rc["points_count"], 15)
      self.assertEqual(len(snap["route_coords"]), rc["points_count"])

      # Feature 6: Off-route suppresses TBT/SDI/lane/route while preserving road_limit_speed
      _ws_client_send_json(item_socks["navigation_status"], _make_item_update(sid, "navigation_status", 2, {
        "mode": "off_route", "guidance_active": False, "off_route": True, "route_present": True,
      }))
      for _ in range(40):
        snap = state.snapshot()
        if snap["off_route"]:
          break
        time.sleep(0.02)
      self.assertTrue(snap["off_route"])
      self.assertIsNone(snap["tbt"])
      self.assertFalse(snap["lane_guidance"]["active"])
      self.assertFalse(snap["route_curve"]["active"])
      self.assertEqual(snap["road_limit"]["cam_type"], 0)
      self.assertEqual(snap["road_limit"]["road_limit_speed"], 100)

      # Tombstone on traffic_signal clears C-ITS immediately
      _ws_client_send_json(item_socks["traffic_signal"], _make_item_update(
        sid, "traffic_signal", 2, None, present=False, reason="passed",
      ))
      for _ in range(40):
        snap = state.snapshot()
        if snap["traffic_signal"] is None:
          break
        time.sleep(0.02)
      self.assertIsNone(snap["traffic_signal"])

      # Control socket close clears connected state cleanly
      ctrl.close()
      for _ in range(50):
        snap = state.snapshot()
        if not snap["connected"]:
          break
        time.sleep(0.02)
      self.assertFalse(snap["connected"])
      self.assertIsNone(snap["road_limit"])
      self.assertEqual(snap["rx_errors"], 0)
    finally:
      stop_ev.set()
      for s in sockets:
        try:
          s.close()
        except OSError:
          pass
      srv.shutdown()
      srv.server_close()

  def test_atc_tmap_recommended_lane_fusion(self) -> None:
    lg = {
      "active": True,
      "count": 4,
      "recommended_lanes": [3, 4],
      "available_lanes": [3, 4],
      "direction_lanes": {"fork_right": [3, 4]},
    }
    # Ego already in recommended lane 3 of 4 -> holds lane 3 (0 lane changes needed!)
    used, steps, in_rec, tgt = resolve_tmap_lane_target(lg, cur_lane=3, lane_cnt=4, side="right")
    self.assertTrue(used)
    self.assertEqual(steps, 0)
    self.assertTrue(in_rec)
    self.assertEqual(tgt, 3)

    # Ego in lane 1 of 4 -> needs 2 lane changes to lane 3 (NOT 3 moves to lane 4)
    used, steps, in_rec, tgt = resolve_tmap_lane_target(lg, cur_lane=1, lane_cnt=4, side="right")
    self.assertTrue(used)
    self.assertEqual(steps, 2)
    self.assertFalse(in_rec)
    self.assertEqual(tgt, 3)

    # Lane-count mismatch -> safe fallback (used=False)
    used, steps, in_rec, tgt = resolve_tmap_lane_target(lg, cur_lane=2, lane_cnt=3, side="right")
    self.assertFalse(used)

    # Full Ev4AtcController.update() verification: ego in lane 3 holds lane 3 with TMAP badge
    atc = Ev4AtcController()
    cs = SimpleNamespace(
      vEgo=25.0,
      steeringAngleDeg=0.0,
      steeringPressed=False,
      leftBlinker=False,
      rightBlinker=False,
      leftBlindspot=False,
      rightBlindspot=False,
      buttonEvents=(),
      cruiseState=SimpleNamespace(enabled=True, speed=27.8),
    )
    ev4_shm = {
      "adasis": {"available": True, "link_class": 1, "road_class": 1, "tunnel_active": False},
      "lane_cam": {
        "available": True, "lane_pos_valid": True, "current_lane": 3, "lane_count": 4,
        "left_style": "dashed", "right_style": "dashed",
      },
      "rear_radar": {"available": True, "left": {}, "right": {}},
    }
    nda_shm = {
      "is_highway": True,
      "tbt": {"active": True, "dir": "fork_right", "dist_m": 700, "label": "판교IC", "source": "carrotnavi_v2"},
      "lane_guidance": lg,
    }
    dec_hold = atc.update(
      carstate=cs, lateral_active=True, v_cruise_kph=100.0, cruise_enabled=True,
      ev4_shm=ev4_shm, nda_shm=nda_shm, cits_shm={},
      atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True,
      left_geom_ok=True, right_geom_ok=True, now=10.0, publish_shm=False,
    )
    self.assertFalse(dec_hold.active)
    self.assertEqual(dec_hold.tmap_target_lane, 3)
    self.assertIn("추천차로(3차로)", dec_hold.hud_badge)

    # Now ego is in lane 2 of 4 -> ATC initiates pre_lane_right targeting lane 3
    ev4_shm["lane_cam"]["current_lane"] = 2
    dec_move = atc.update(
      carstate=cs, lateral_active=True, v_cruise_kph=100.0, cruise_enabled=True,
      ev4_shm=ev4_shm, nda_shm=nda_shm, cits_shm={},
      atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True,
      left_geom_ok=True, right_geom_ok=True, now=10.5, publish_shm=False,
    )
    self.assertTrue(dec_move.active)
    self.assertEqual(dec_move.action, "pre_lane_right")
    self.assertEqual(dec_move.tmap_target_lane, 3)

  def test_hud_camera_ar_consumes_carrotnavi_v2(self) -> None:
    try:
      from PIL import Image
      from openpilot.selfdrive.controls.neokii.turzx_hud import (
        AR_CAM_WIN_H,
        AR_CAM_WIN_W,
        HudTelemetryState,
        TurzxHudRenderer,
      )
    except ImportError:
      self.skipTest("PIL not available")

    nda_status = {
      "active": 1,
      "protocol": "carrotnavi_v2",
      "carrot_v2_connected": True,
      "tbt": {
        "active": True,
        "dir": "fork_right",
        "dist_m": 420,
        "label": "판교IC (분당)",
        "next_dir": "left",
        "next_dist_m": 250,
        "source": "carrotnavi_v2",
      },
      "lane_guidance": {
        "active": True,
        "count": 4,
        "recommended_lanes": [3, 4],
      },
      "route_curve": {
        "active": True,
        "target_speed_kph": 54.0,
        "points_count": 48,
      },
    }
    st = HudTelemetryState()
    st.onroad = True
    st.engaged = True
    st.lat_active = True
    st.v_kph = 78.0
    st.apply_navi_tbt(nda_status)
    self.assertTrue(st.tbt_active)
    self.assertEqual(st.tbt_source, "carrotnavi_v2")
    self.assertEqual(st.tbt_dir, "fork_right")
    self.assertEqual(st.tbt_next_dir, "left")
    self.assertEqual(st.tmap_rec_lanes, [3, 4])
    self.assertEqual(st.tmap_lane_count, 4)
    self.assertAlmostEqual(st.route_curve_kph, 54.0, places=1)

    renderer = TurzxHudRenderer()
    cam = Image.new("RGB", (AR_CAM_WIN_W, AR_CAM_WIN_H), (38, 48, 62))
    im = renderer.render(st, {"page": 1, "theme": "dark", "center_mode": "camera_ar"}, camera_frame=cam)
    self.assertEqual(im.size, (1920, 462))

  def test_cits_movements_and_ui_counter_fallback(self) -> None:
    # No `lights` block -> derive from C-ITS `movements` + `ui_counter`
    ts = v2.convert_v2_traffic_signal_to_nda({
      "visible": True,
      "distance_m": 82,
      "movements": {
        "straight": {"state": "RED_LIGHT_ON", "remain_sec": 0},
        "left": {"state": "GREEN_LIGHT_ON", "remain_sec": 9},
      },
      "ui_counter": {"remain_sec": 15},
    })
    self.assertIsNotNone(ts)
    assert ts is not None
    self.assertTrue(ts["isRedLightOn"])
    self.assertTrue(ts["isLeftLightOn"])
    self.assertFalse(ts["isGreenLightOn"])
    self.assertEqual(ts["leftLightRemainTime"], 9)
    self.assertEqual(ts["distance"], 82)

    # visible=False clears immediately
    self.assertIsNone(v2.convert_v2_traffic_signal_to_nda({"visible": False, "distance_m": 20}))

  def test_navi_controller_resolve_external_protocol_priority(self) -> None:
    # Stub cereal/params/realtime only if absent on desktop host so we can verify real navi_controller logic
    added_stubs: list[str] = []
    for mod_name in (
      "openpilot.cereal",
      "openpilot.cereal.messaging",
      "openpilot.common.numpy_fast",
      "openpilot.common.params",
      "openpilot.common.realtime",
    ):
      if mod_name not in sys.modules:
        try:
          __import__(mod_name)
        except Exception:
          m = types.ModuleType(mod_name)
          if mod_name.endswith("numpy_fast"):
            m.clip = lambda x, lo, hi: max(lo, min(hi, x))  # type: ignore[attr-defined]
            m.interp = lambda x, xp, fp: fp[0]  # type: ignore[attr-defined]
            m.mean = lambda xs: (sum(xs) / len(xs)) if xs else 0.0  # type: ignore[attr-defined]
          elif mod_name.endswith("params"):
            m.Params = lambda: SimpleNamespace(get=lambda k: None, get_bool=lambda k: True)  # type: ignore[attr-defined]
          elif mod_name.endswith("realtime"):
            m.Ratekeeper = lambda *a, **kw: SimpleNamespace(keep_time=lambda: None)  # type: ignore[attr-defined]
            m.set_core_affinity = lambda *a, **kw: None  # type: ignore[attr-defined]
          sys.modules[mod_name] = m
          added_stubs.append(mod_name)
    try:
      from openpilot.selfdrive.controls.neokii import navi_controller as nc

      now = 100.0
      v2_rl = {"road_limit_speed": 100, "cam_type": 1, "cam_limit_speed": 100, "cam_limit_speed_left_dist": 300.0}
      nda_rl = {"road_limit_speed": 80}

      # 1) Live CarrotNavi v2 wins over live NDA & CarrotLink
      proto, act, rl, *_ = nc.resolve_external_protocol(
        1, nda_rl, None, now, now,
        1, nda_rl, None, now, now,
        now,
        v2_connected=True, v2_road_limit=v2_rl, v2_traffic_signal=None,
        v2_last_updated=now, v2_last_valid_mono=now,
      )
      self.assertEqual(proto, "carrotnavi_v2")
      self.assertEqual(act, nc.NAVI_ACTIVE_EXTERNAL_NDA)
      self.assertEqual(rl["road_limit_speed"], 100)

      # 2) Existing 11-arg positional call (no v2) stays 100% backwards-compatible
      proto2, act2, rl2, *_ = nc.resolve_external_protocol(
        1, nda_rl, None, now, now,
        0, None, None, 0.0, 0.0,
        now,
      )
      self.assertEqual(proto2, "nda")
      self.assertEqual(act2, 1)
      self.assertEqual(rl2["road_limit_speed"], 80)
    finally:
      for m in added_stubs:
        sys.modules.pop(m, None)


if __name__ == "__main__":
  unittest.main()
