from __future__ import annotations

import json
import os
import tempfile
import threading
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request as UrlRequest, urlopen


class _FakeParams:
  def __init__(self, initial: dict | None = None):
    self._data = dict(initial or {})
    self._lock = threading.Lock()

  def get(self, key: str, return_default: bool = False):
    with self._lock:
      if key in self._data:
        return self._data[key]
      if return_default:
        return None
      return None

  def get_bool(self, key: str) -> bool:
    with self._lock:
      v = self._data.get(key)
      if v is None:
        return False
      if isinstance(v, bool):
        return v
      if isinstance(v, bytes):
        return v.strip() == b"1"
      return str(v).strip().lower() in ("1", "true")

  def put(self, key: str, value, block: bool = False) -> None:
    with self._lock:
      self._data[key] = value

  def put_bool(self, key: str, value: bool, block: bool = False) -> None:
    with self._lock:
      self._data[key] = bool(value)

  def remove(self, key: str) -> None:
    with self._lock:
      self._data.pop(key, None)


def _http_json(url: str, method: str = "GET", body: dict | None = None) -> tuple[int, dict]:
  data = json.dumps(body).encode("utf-8") if body is not None else None
  headers = {"Accept": "application/json"}
  if data is not None:
    headers["Content-Type"] = "application/json"
  req = UrlRequest(url, data=data, headers=headers, method=method)
  try:
    with urlopen(req, timeout=5) as resp:
      return int(resp.status), json.loads(resp.read().decode("utf-8"))
  except HTTPError as exc:
    raw = exc.read().decode("utf-8", errors="replace")
    try:
      payload = json.loads(raw) if raw.strip() else {}
    except json.JSONDecodeError:
      payload = {"raw": raw}
    return int(exc.code), payload


class TestSccAutoDetection(unittest.TestCase):
  def _load(self):
    try:
      from opendbc.car.hyundai.interface import detect_hyundai_scc_bus
      from opendbc.car.hyundai.values import CAR, HyundaiFlags
      return detect_hyundai_scc_bus, CAR, HyundaiFlags
    except Exception as exc:
      self.skipTest(f"opendbc unavailable in this env: {exc}")

  def test_canfd_auto_and_overrides(self) -> None:
    detect, CAR, HyundaiFlags = self._load()

    ev4_flags = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC)
    ev4_fp = {
      0: {0x35: 32, 0x100: 32},
      1: {0x3C0: 8},
      2: {0x1A0: 32, 0x160: 16},
    }
    self.assertEqual(
      detect(ev4_flags, CAR.KIA_EV4, ev4_fp, scc_bus_mode=0),
      (2, True, "canfd_auto_scc2_0x1a0_cam"),
    )

    # CANFD_RADAR_SCC car rewired to Bus 2 should auto-detect SCC2
    radar_flags = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_RADAR_SCC)
    self.assertEqual(
      detect(radar_flags, CAR.HYUNDAI_IONIQ_5, ev4_fp, scc_bus_mode=0),
      (2, True, "canfd_auto_scc2_0x1a0_cam"),
    )

    # CAN-FD stock ECAN SCC0 even when legacy SccOnBus2=True should auto-detect SCC0
    ecan_fp = {
      0: {0x35: 32},
      1: {0x1A0: 32, 0x110: 32},
      2: {0x160: 16},
    }
    self.assertEqual(
      detect(radar_flags, CAR.HYUNDAI_IONIQ_5, ecan_fp, scc_bus_mode=0, scc_on_bus2_legacy=True),
      (0, False, "canfd_auto_scc0_0x1a0_ecan"),
    )

    # Force SCC0 overrides EV4 CANFD_CAMERA_SCC + 0x1A0 on Bus 2 + SccOnBus2
    self.assertEqual(
      detect(ev4_flags, CAR.KIA_EV4, ev4_fp, scc_bus_mode=1, scc_on_bus2_legacy=True),
      (0, False, "forced_scc0"),
    )

    # Force SCC2 overrides ECAN 0x1A0
    self.assertEqual(
      detect(radar_flags, CAR.HYUNDAI_IONIQ_5, ecan_fp, scc_bus_mode=2),
      (2, True, "forced_scc2"),
    )

    # Docs / empty fingerprint preserves static model default
    self.assertEqual(
      detect(ev4_flags, CAR.KIA_EV4, {}, scc_bus_mode=0, scc_on_bus2_legacy=True, docs=True),
      (2, True, "canfd_model_default_scc2"),
    )
    self.assertEqual(
      detect(radar_flags, CAR.HYUNDAI_IONIQ_5, {}, scc_bus_mode=0, docs=True),
      (0, False, "canfd_model_default_scc0"),
    )

  def test_legacy_can_auto_and_overrides(self) -> None:
    detect, CAR, HyundaiFlags = self._load()

    # Legacy CAN auto SCC2 (0x420 on Bus 2, not Bus 0)
    self.assertEqual(
      detect(0, CAR.HYUNDAI_SONATA, {0: {0x2B0: 5}, 2: {0x420: 8}}, scc_bus_mode=0),
      (2, False, "can_auto_scc2_0x420_bus2"),
    )

    # Legacy CAN auto SCC0 (0x420 on Bus 0, not Bus 2)
    self.assertEqual(
      detect(int(HyundaiFlags.CAMERA_SCC), CAR.HYUNDAI_SONATA, {0: {0x420: 8}, 2: {0x340: 8}}, scc_bus_mode=0),
      (0, False, "can_auto_scc0_0x420_bus0"),
    )

    # Legacy CAN forced SCC2 keeps camera_scc_canfd=False
    self.assertEqual(
      detect(0, CAR.HYUNDAI_SONATA, {0: {0x420: 8}}, scc_bus_mode=2),
      (2, False, "forced_scc2"),
    )

  def test_car_interface_get_params_respects_mode(self) -> None:
    try:
      from opendbc.car.hyundai.interface import CarInterface
      from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
    except Exception as exc:
      self.skipTest(f"opendbc interface unavailable: {exc}")

    # Test docs=True stays deterministic on EV4
    ev4_cp = CarInterface.get_params(CAR.KIA_EV4, {0: {}, 1: {}, 2: {}}, [], False, False, docs=True)
    self.assertEqual(int(ev4_cp.sccBus), 2)
    self.assertTrue(bool(ev4_cp.flags & HyundaiFlags.CANFD_CAMERA_SCC))
    self.assertTrue(bool(ev4_cp.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CAMERA_SCC))


class TestWebDashcamAndSccApi(unittest.TestCase):
  def setUp(self) -> None:
    try:
      from openpilot.selfdrive.controls.neokii.ntune_web import NTuneWebHandler, NTuneWebServer
    except Exception as exc:
      self.fail(f"ntune_web unavailable: {exc}")

    self._tmp = tempfile.TemporaryDirectory()
    self.conf_path = self._tmp.name
    self.params = _FakeParams({
      "IsOffroad": True,
      "OpenpilotEnabledToggle": True,
      "SelectedCar_v2": "Kia EV4 2025",
      "SccOnBus2": False,
      "CarFingerprints": json.dumps({
        "0": {"53": 32, "256": 32},
        "1": {"960": 8},
        "2": {"416": 32, "352": 16},
      }),
    })
    self.server = NTuneWebServer(
      ("127.0.0.1", 0),
      NTuneWebHandler,
      conf_path=self.conf_path,
      params=self.params,
      repo_path=self.conf_path,
      start_collector=False,
    )
    self.base_url = f"http://127.0.0.1:{self.server.bind_port}"
    self._thread = threading.Thread(target=self.server.serve_forever, daemon=True)
    self._thread.start()

  def tearDown(self) -> None:
    if hasattr(self, "server"):
      self.server.shutdown()
      self.server.server_close()
    if hasattr(self, "_tmp"):
      self._tmp.cleanup()

  def test_state_exposes_scc_auto_and_dashcam(self) -> None:
    code, state = _http_json(f"{self.base_url}/api/state")
    self.assertEqual(code, 200)
    dev = state["device"]
    self.assertIn("scc_bus", dev)
    self.assertIn("dashcam", dev)
    self.assertEqual(dev["scc_bus"]["mode"], 0)
    self.assertEqual(dev["scc_bus"]["detected_bus"], 2)
    self.assertIn("SCC2", dev["scc_bus"]["summary"])
    self.assertFalse(dev["dashcam"]["enabled"])
    self.assertTrue(dev["dashcam"]["can_toggle"])

  def test_ntune_scc_bus_mode_syncs_legacy_param_offroad(self) -> None:
    code, res = _http_json(
      f"{self.base_url}/api/ntune",
      method="POST",
      body={"group": "scc_v3", "values": {"sccBusMode": 2}},
    )
    self.assertEqual(code, 200)
    self.assertEqual(res["values"]["sccBusMode"], 2.0)
    self.assertTrue(self.params.get_bool("SccOnBus2"))

    code2, _ = _http_json(
      f"{self.base_url}/api/ntune",
      method="POST",
      body={"group": "scc_v3", "values": {"sccBusMode": 0}},
    )
    self.assertEqual(code2, 200)
    self.assertFalse(self.params.get_bool("SccOnBus2"))

    code3, _ = _http_json(
      f"{self.base_url}/api/ntune",
      method="POST",
      body={"group": "scc_v3", "values": {"sccBusMode": 1}},
    )
    self.assertEqual(code3, 200)
    self.assertFalse(self.params.get_bool("SccOnBus2"))

  def test_dashcam_offroad_toggle(self) -> None:
    code, res = _http_json(f"{self.base_url}/api/dashcam", method="POST", body={"enabled": True})
    self.assertEqual(code, 200)
    self.assertTrue(res["dashcam_mode"])
    self.assertFalse(res["onroad_cycle_requested"])
    self.assertFalse(self.params.get_bool("OpenpilotEnabledToggle"))
    self.assertFalse(self.params.get_bool("OnroadCycleRequested"))

    code2, res2 = _http_json(f"{self.base_url}/api/dashcam", method="POST", body={"enabled": False})
    self.assertEqual(code2, 200)
    self.assertFalse(res2["dashcam_mode"])
    self.assertTrue(self.params.get_bool("OpenpilotEnabledToggle"))

  def test_dashcam_onroad_safety_guards_and_standstill_cycle(self) -> None:
    self.params.put_bool("IsOffroad", False)

    # Moving -> 409
    self.server.summary_collector.set_live_vehicle_state_for_test(
      onroad=True, car_alive=True, gear="D", v_ego=8.0, standstill=False, engaged=False,
    )
    code, _ = _http_json(f"{self.base_url}/api/dashcam", method="POST", body={"enabled": True})
    self.assertEqual(code, 409)
    self.assertTrue(self.params.get_bool("OpenpilotEnabledToggle"))

    # Engaged at standstill -> 409
    self.server.summary_collector.set_live_vehicle_state_for_test(
      onroad=True, car_alive=True, gear="D", v_ego=0.0, standstill=True, engaged=True,
    )
    code, _ = _http_json(f"{self.base_url}/api/dashcam", method="POST", body={"enabled": True})
    self.assertEqual(code, 409)

    # Stale / car_alive=False -> 409
    self.server.summary_collector.set_live_vehicle_state_for_test(
      onroad=True, car_alive=False, gear="P", v_ego=0.0, standstill=True, engaged=False,
      updated_mono=time.monotonic() - 10.0,
    )
    code, _ = _http_json(f"{self.base_url}/api/dashcam", method="POST", body={"enabled": True})
    self.assertEqual(code, 409)

    # dashcamOnly=True blocks disabling dashcam mode -> 409
    self.params.put("CarParams", {"carFingerprint": "UNSUP", "sccBus": 0, "flags": 0, "passive": True, "dashcamOnly": True})
    self.params.put_bool("OpenpilotEnabledToggle", False)
    self.server.summary_collector.set_live_vehicle_state_for_test(
      onroad=True, car_alive=True, gear="P", v_ego=0.0, standstill=True, engaged=False,
    )
    code, _ = _http_json(f"{self.base_url}/api/dashcam", method="POST", body={"enabled": False})
    self.assertEqual(code, 409)
    # Staying ON is allowed (or cycles cleanly)
    self.params.put("CarParams", {"carFingerprint": "KIA_EV4", "sccBus": 2, "flags": 0, "passive": False, "dashcamOnly": False})
    self.params.put_bool("OpenpilotEnabledToggle", True)
    self.params.remove("OnroadCycleRequested")

    # Standstill disengaged fresh -> 200 + OnroadCycleRequested=True
    code, res = _http_json(f"{self.base_url}/api/dashcam", method="POST", body={"enabled": True})
    self.assertEqual(code, 200)
    self.assertTrue(res["onroad_cycle_requested"])
    self.assertFalse(self.params.get_bool("OpenpilotEnabledToggle"))
    self.assertTrue(self.params.get_bool("OnroadCycleRequested"))

    # Rapid 2nd request within cooldown -> 409
    code, _ = _http_json(f"{self.base_url}/api/dashcam", method="POST", body={"enabled": False})
    self.assertEqual(code, 409)

    # Invalid payload -> 400
    code, _ = _http_json(f"{self.base_url}/api/dashcam", method="POST", body={})
    self.assertEqual(code, 400)


if __name__ == "__main__":
  unittest.main()
