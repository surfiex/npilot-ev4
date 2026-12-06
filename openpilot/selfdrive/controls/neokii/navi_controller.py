#!/usr/bin/env python3
import json
import math
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from threading import Thread

import numpy as np
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.numpy_fast import clip, interp, mean
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper, set_core_affinity

try:
  import fcntl
except ImportError:
  fcntl = None

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args, **_kwargs):
    return None

try:
  from openpilot.selfdrive.controls.ntune import ntune_scc_get
except Exception:
  def ntune_scc_get(_key):
    return 1.0

CAMERA_SPEED_FACTOR = 1.05
ROAD_LIMIT_SERVICE = b'EON:ROAD_LIMIT_SERVICE:v2'
REAR_CAMERA_TYPES = {75, 76, 86, 87, 88, 89}
NAVI_ACTIVE_NONE = 0
NAVI_ACTIVE_EXTERNAL_NDA = 1
NAVI_ACTIVE_EXTERNAL_HDA = 2
NAVI_ACTIVE_STOCK_ADASIS = 3
NDA_TIMEOUT_S = 6.0
NDA_EMPTY_GRACE_S = 10.0
NAVI_NDA_STATUS_SHM_PATH = "/dev/shm/navi_nda_status.json"
FLAT_NDA_ROAD_KEYS = (
  "road_limit_speed",
  "cam_limit_speed",
  "cam_limit_speed_left_dist",
  "cam_type",
  "section_limit_speed",
  "section_left_dist",
  "current_road_name",
  "is_highway",
  "is_nda2",
)
terminate_flag = threading.Event()
_NDA_SHM_CACHE_MTIME = None
_NDA_SHM_CACHE_DATA = None


def _safe_int(val, default=0):
  try:
    return int(round(float(val)))
  except (TypeError, ValueError):
    return default


def _safe_float(val, default=0.0):
  try:
    v = float(val)
    return v if math.isfinite(v) else default
  except (TypeError, ValueError):
    return default


def extract_road_limit_dict(json_obj):
  """Extract road_limit payload from either nested {'road_limit': {...}} or flat NDA JSON."""
  if not isinstance(json_obj, dict):
    return None
  rl = json_obj.get("road_limit")
  if isinstance(rl, dict):
    return rl
  if any(k in json_obj for k in FLAT_NDA_ROAD_KEYS):
    return json_obj
  return None


def has_external_navi_data(road_limit, traffic_signal=None) -> bool:
  """Return True when external NDA (Tmap / Naver Map) carries live visible road/camera/signal data."""
  if isinstance(road_limit, dict):
    if _safe_int(road_limit.get("road_limit_speed", 0)) > 0:
      return True
    cam_type = _safe_int(road_limit.get("cam_type", 0))
    cam_spd = _safe_int(road_limit.get("cam_limit_speed", 0))
    cam_dist = _safe_float(road_limit.get("cam_limit_speed_left_dist", 0.0), 0.0)
    if cam_spd > 0 and cam_dist > 0.0:
      return True
    if cam_type == 22 and cam_dist > 0.0:
      return True
    if cam_type in REAR_CAMERA_TYPES and cam_spd > 0:
      hold_dist = _safe_float(road_limit.get("cam_rear_hold_dist", 0.0), 0.0)
      if hold_dist > 0.0 and cam_dist > -hold_dist:
        return True
    if _safe_int(road_limit.get("section_limit_speed", 0)) > 0 and _safe_int(road_limit.get("section_left_dist", 0)) > 0:
      return True
    if str(road_limit.get("current_road_name", "") or "").strip():
      return True
  if isinstance(traffic_signal, dict) and _safe_int(traffic_signal.get("distance", 0)) > 0:
    if (traffic_signal.get("isRedLightOn") or traffic_signal.get("isLeftLightOn") or
        traffic_signal.get("isGreenLightOn")):
      return True
  return False


def _adasis_has_meaningful_data(adasis, car_nav_speed_limit=0) -> bool:
  if _safe_int(car_nav_speed_limit) > 0:
    return True
  if not isinstance(adasis, dict) or not adasis.get("available"):
    return False
  if _safe_int(adasis.get("speed_limit_kph", 0)) > 0:
    return True
  if _safe_int(adasis.get("cam_speed_kph", 0)) > 0 and _safe_float(adasis.get("cam_dist_m", 0.0)) > 0.0:
    return True
  if _safe_float(adasis.get("bump_dist_m", 0.0)) > 0.0:
    return True
  if _safe_int(adasis.get("section_speed_kph", 0)) > 0 and _safe_float(adasis.get("section_dist_m", 0.0)) > 0.0:
    return True
  return False


def resolve_navi_source(
  ext_active: int,
  road_limit,
  traffic_signal,
  last_valid_data_mono: float,
  now: float,
  adasis,
  car_nav_speed_limit: int = 0,
  stock_backup_enabled: bool = True,
  empty_grace_s: float = NDA_EMPTY_GRACE_S,
) -> tuple[str, int]:
  """Resolve navigation priority:
  1. External NDA (Tmap / Naver Map) when active and delivering fresh non-empty data
  2. Stock EV4 Navi (ccNC ADASIS + 0x364) when NDA is unavailable or not visible/empty
  3. External NDA standby (connected without road data while stock navi is also empty) or none
  """
  ext_code = _safe_int(ext_active, 0)
  ext_on = ext_code in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA)
  ext_has_data = ext_on and (
    has_external_navi_data(road_limit, traffic_signal) or
    (last_valid_data_mono > 0.0 and (now - last_valid_data_mono) <= max(float(empty_grace_s), NDA_TIMEOUT_S))
  )
  if ext_has_data:
    return "external", ext_code

  if stock_backup_enabled:
    adasis_ok = isinstance(adasis, dict) and bool(adasis.get("available"))
    adasis_val = _adasis_has_meaningful_data(adasis, car_nav_speed_limit)
    if (not ext_on and (adasis_ok or _safe_int(car_nav_speed_limit) > 0)) or (ext_on and adasis_val):
      return "stock_adasis", NAVI_ACTIVE_STOCK_ADASIS

  if ext_on:
    return "external_standby", ext_code
  return "none", NAVI_ACTIVE_NONE


def _read_proc_gateways(path: str = "/proc/net/route") -> list[str]:
  gateways: list[str] = []
  try:
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
      lines = f.readlines()[1:]
    for line in lines:
      parts = line.strip().split()
      if len(parts) < 4:
        continue
      gw_hex = parts[2]
      flags = int(parts[3], 16)
      if not (flags & 0x2) or gw_hex == "00000000":
        continue
      ip_str = socket.inet_ntoa(struct.pack("<I", int(gw_hex, 16)))
      if not ip_str.startswith("127.") and ip_str not in gateways:
        gateways.append(ip_str)
  except Exception:
    pass
  return gateways


def _read_proc_arp_neighbors(path: str = "/proc/net/arp") -> list[str]:
  neighbors: list[str] = []
  try:
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
      lines = f.readlines()[1:]
    for line in lines:
      parts = line.strip().split()
      if len(parts) < 4:
        continue
      ip_str, _hw_type, flags_hex, mac = parts[0], parts[1], parts[2], parts[3]
      try:
        flags = int(flags_hex, 16)
      except ValueError:
        flags = 0
      if flags == 0 or mac == "00:00:00:00:00:00" or ip_str.startswith("127."):
        continue
      if ip_str not in neighbors:
        neighbors.append(ip_str)
  except Exception:
    pass
  return neighbors


def discover_network_targets() -> dict:
  """Discover all active non-loopback IPv4 interfaces, subnet broadcasts, gateways, and live ARP peers."""
  ifaces = []
  broadcasts: list[str] = []
  local_ips: set[str] = set()

  iface_names: list[str] = []
  try:
    if os.path.isdir("/sys/class/net"):
      iface_names = sorted(n for n in os.listdir("/sys/class/net") if n != "lo")
  except Exception:
    iface_names = []
  if not iface_names:
    iface_names = ["wlan0", "wlan1", "ap0", "usb0", "rndis0", "eth0", "br0"]

  if fcntl is not None:
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        for iface in iface_names:
          try:
            req = struct.pack('256s', iface[:15].encode('utf-8'))
            ip = socket.inet_ntoa(fcntl.ioctl(s.fileno(), 0x8915, req)[20:24])
            if ip.startswith("127.") or ip == "0.0.0.0":
              continue
            local_ips.add(ip)
            try:
              mask = socket.inet_ntoa(fcntl.ioctl(s.fileno(), 0x891b, req)[20:24])
            except Exception:
              mask = "255.255.255.0"
            try:
              brd = socket.inet_ntoa(fcntl.ioctl(s.fileno(), 0x8919, req)[20:24])
            except Exception:
              ip_i = struct.unpack("!I", socket.inet_aton(ip))[0]
              mask_i = struct.unpack("!I", socket.inet_aton(mask))[0]
              brd = socket.inet_ntoa(struct.pack("!I", ip_i | (~mask_i & 0xFFFFFFFF)))
            ifaces.append({"iface": iface, "ip": ip, "mask": mask, "brd": brd})
            if brd and brd != "0.0.0.0" and brd not in broadcasts:
              broadcasts.append(brd)
          except Exception:
            continue
    except Exception:
      pass

  if broadcasts and "255.255.255.255" not in broadcasts:
    broadcasts.append("255.255.255.255")

  gateways = [ip for ip in _read_proc_gateways() if ip not in local_ips]
  neighbors = [ip for ip in _read_proc_arp_neighbors() if ip not in local_ips and ip not in gateways]
  return {
    "ifaces": ifaces,
    "broadcasts": broadcasts,
    "gateways": gateways,
    "neighbors": neighbors,
    "local_ips": sorted(local_ips),
  }


def write_navi_nda_status_shm(payload: dict, path: str = NAVI_NDA_STATUS_SHM_PATH) -> bool:
  parent = os.path.dirname(path)
  if not parent or not os.path.isdir(parent):
    return False
  tmp_path = f"{path}.tmp.{os.getpid()}"
  try:
    with open(tmp_path, "w", encoding="utf-8") as f:
      json.dump(payload, f, separators=(",", ":"), ensure_ascii=False)
    os.replace(tmp_path, path)
    return True
  except Exception:
    try:
      if os.path.exists(tmp_path):
        os.unlink(tmp_path)
    except Exception:
      pass
    return False


def read_navi_nda_status_shm(path: str = NAVI_NDA_STATUS_SHM_PATH, max_age_s: float = 6.0) -> dict | None:
  global _NDA_SHM_CACHE_MTIME, _NDA_SHM_CACHE_DATA
  try:
    st = os.stat(path)
  except OSError:
    return None
  if max_age_s > 0.0 and (time.time() - st.st_mtime) > max_age_s:
    return None
  if _NDA_SHM_CACHE_MTIME == st.st_mtime and _NDA_SHM_CACHE_DATA is not None:
    return _NDA_SHM_CACHE_DATA
  try:
    with open(path, "r", encoding="utf-8") as f:
      data = json.load(f)
    if isinstance(data, dict):
      _NDA_SHM_CACHE_MTIME = st.st_mtime
      _NDA_SHM_CACHE_DATA = data
      return data
  except Exception:
    return None
  return None


def _is_stock_adasis_enabled() -> bool:
  try:
    return float(ntune_scc_get("ev4StockAdasisLimit")) >= 0.5
  except Exception:
    return True


def _adasis_cam_type(cam_kind: int, is_rear: bool = False) -> int:
  """Map EV4 ADASIS camera kind/rear flag to openpilot naviData.camType."""
  if is_rear:
    return 76 if cam_kind == 1 else 75
  if cam_kind == 1:
    return 2
  if cam_kind == 3:
    return 7
  return 1


def camera_distance(cam_type, distance, hold_distance, travel, source_age=0., v_ego=0.):
  """Normalize v2 signed camera distance for existing positive-distance consumers."""
  if cam_type in REAR_CAMERA_TYPES and hold_distance is not None:
    try:
      distance, hold_distance, source_age = float(distance), float(hold_distance), float(source_age)
      if not all(math.isfinite(v) for v in (distance, hold_distance, source_age, travel, v_ego)) or \
         hold_distance <= 0 or source_age < 0:
        return 0, False
      current = distance - (max(travel, 0.) + source_age * max(v_ego, 0.))
      if current < -hold_distance:
        return 0, False
      passed = current <= 0.
      remaining = hold_distance + current if passed else current
      return min(max(math.ceil(remaining), 1), 32767), passed
    except (TypeError, ValueError, OverflowError):
      return 0, False
  # Legacy senders retain their existing positive-distance contract.
  return int(max(distance - travel, 0)) if distance > 0 else 0, False


class RearCameraMotion:
  """One publisher-owned source sample; heartbeats never restart its travel."""
  def __init__(self):
    self.key = None
    self.last_time = 0.
    self.last_speed = 0.
    self.travel = 0.

  def update(self, cam_type, distance, hold, source_id, received_at, now, age, speed):
    if cam_type not in REAR_CAMERA_TYPES or hold is None:
      self.key = None
      return camera_distance(cam_type, distance, hold, max(now - received_at, 0.) * speed)
    try:
      distance, hold, age, speed = float(distance), float(hold), float(age), float(speed)
      if not all(math.isfinite(v) for v in (distance, hold, age, speed, received_at, now)) or hold <= 0 or age < 0:
        raise ValueError('Invalid rear sample')
      speed = max(speed, 0.)
      key = (source_id if source_id is not None else received_at, cam_type, distance, hold)
      if key != self.key:
        self.travel = (max(now - received_at, 0.) + age) * speed
        self.key = key
      else:
        self.travel += max(now - self.last_time, 0.) * (self.last_speed + speed) / 2.
      self.last_time, self.last_speed = now, speed
      return camera_distance(cam_type, distance, hold, self.travel)
    except (TypeError, ValueError, OverflowError):
      self.key = None
      return 0, False


class Port:
  BROADCAST_PORT = 2899
  RECEIVE_PORT = 3843
  LOCATION_PORT = BROADCAST_PORT


class NaviServer:
  def __init__(self):
    self.sm = messaging.SubMaster(['gpsLocationExternal', 'carState'])

    self.json_road_limit = None
    self.json_traffic_signal = None
    self.active = 0
    self.last_updated = 0.0
    self.last_updated_active = 0.0
    self.last_valid_data_mono = 0.0
    self.last_exception = None
    self.lock = threading.Lock()
    self.remote_addr = None

    self.remote_gps_addr = None
    self.last_time_location = 0
    self.nobsd_running = False
    self.v_ego = 0.0
    self.car_nav_speed_limit = 0
    self.location = None

    # NDA live reception & discovery diagnostics
    self.rx_packets = 0
    self.rx_errors = 0
    self.last_rx_mono = 0.0
    self.last_remote_ip = ""
    self.last_error_msg = ""
    self.broadcast_count = 0
    self.broadcast_ifaces: list[str] = []
    self.broadcast_gateways: list[str] = []
    self.broadcast_addrs: list[str] = []

    broadcast = Thread(target=self.broadcast_thread, daemon=True)
    broadcast.start()

    base_dir = os.path.dirname(os.path.abspath(__file__))
    for daemon_name in ('ngpsd', 'nobsd'):
      daemon_path = os.path.join(base_dir, daemon_name)
      try:
        proc = subprocess.Popen([daemon_path])
        if daemon_name == 'nobsd':
          self.nobsd_running = proc.poll() is None
      except OSError:
        pass

    update = Thread(target=self.update_thread, args=[self.sm], daemon=True)
    update.start()

    self.gps_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    gps_thread = Thread(target=self.gps_thread, daemon=True)
    gps_thread.start()

  def gps_thread(self):
    rk = Ratekeeper(3.0, print_delay_threshold=None)
    while not terminate_flag.is_set():
      self.gps_timer()
      rk.keep_time()

  def gps_timer(self):
    try:
      if self.remote_gps_addr is not None:
        with self.lock:
          location = self.location

        if location is not None:
          json_location = json.dumps({"location": [
            location.latitude,
            location.longitude,
            location.altitude,
            location.speed,
            location.bearingDeg,
            location.horizontalAccuracy,
            location.unixTimestampMillis,
            location.verticalAccuracy,
            location.bearingAccuracyDeg,
            location.speedAccuracy,
          ]})

          address = (self.remote_gps_addr[0], Port.LOCATION_PORT)
          self.gps_socket.sendto(json_location.encode(), address)
    except Exception:
      self.remote_gps_addr = None

  def get_broadcast_address(self):
    targets = discover_network_targets()
    if targets["broadcasts"]:
      return targets["broadcasts"][0]
    return None

  def broadcast_thread(self):
    targets = None
    frame = 0

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      try:
        try:
          sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        except Exception:
          pass

        while not terminate_flag.is_set():
          try:
            with self.lock:
              nda_linked = self.active in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA) and self.remote_addr is not None

            if not nda_linked:
              if targets is None or frame % 3 == 0:
                targets = discover_network_targets()
                with self.lock:
                  self.broadcast_ifaces = [f"{i['iface']}:{i['ip']}" for i in targets["ifaces"]]
                  self.broadcast_gateways = list(targets["gateways"])
                  self.broadcast_addrs = list(targets["broadcasts"])

              msg = ROAD_LIMIT_SERVICE
              sent_any = False
              # 1) Direct unicast to gateways (phone IP on Android/iOS WiFi hotspot & USB tether)
              for ip in targets["gateways"]:
                try:
                  sock.sendto(msg, (ip, Port.BROADCAST_PORT))
                  sent_any = True
                except OSError:
                  pass
              # 2) True UDP broadcast across every active subnet (/23, /24, /28, USB, AP, etc.)
              for brd in targets["broadcasts"]:
                try:
                  sock.sendto(msg, (brd, Port.BROADCAST_PORT))
                  sent_any = True
                except OSError:
                  pass
              # 3) Direct unicast to known live ARP neighbors (works across /23 even if AP blocks broadcast)
              for ip in targets["neighbors"]:
                try:
                  sock.sendto(msg, (ip, Port.BROADCAST_PORT))
                  sent_any = True
                except OSError:
                  pass
              # 4) Safe periodic fallback scan of each interface's own /24 every ~10s (per-packet safe)
              if frame % 5 == 0:
                local_set = set(targets["local_ips"])
                already = set(targets["gateways"]) | set(targets["neighbors"]) | local_set
                for info in targets["ifaces"]:
                  try:
                    ip_bytes = socket.inet_aton(info["ip"])
                  except OSError:
                    continue
                  for host_i in range(1, 255):
                    if terminate_flag.is_set():
                      break
                    cand = socket.inet_ntoa(ip_bytes[:-1] + bytes([host_i]))
                    if cand in already:
                      continue
                    try:
                      sock.sendto(msg, (cand, Port.BROADCAST_PORT))
                    except OSError:
                      pass
                    if host_i % 32 == 0:
                      time.sleep(0.002)
              if sent_any:
                with self.lock:
                  self.broadcast_count += 1
          except Exception:
            pass

          time.sleep(2.0)
          frame += 1
      except Exception:
        pass

  def update_thread(self, sm):
    rk = Ratekeeper(10, print_delay_threshold=None)

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      while not terminate_flag.is_set():
        sm.update(0)

        if sm.updated['gpsLocationExternal']:
          loc = sm['gpsLocationExternal']
          with self.lock:
            self.location = loc

        if sm.updated['carState']:
          cs = sm['carState']
          v_ego = float(cs.vEgo)
          nav_lim = _safe_int(getattr(getattr(cs, 'exState', None), 'navSpeedLimit', 0), 0)
          with self.lock:
            self.v_ego = v_ego
            self.car_nav_speed_limit = max(0, nav_lim)
          try:
            data_in_bytes = struct.pack('!f', v_ego)
            sock.sendto(data_in_bytes, ('127.0.0.1', 3847))
          except Exception:
            pass

        rk.keep_time()

  def send_sdp(self, sock):
    try:
      if self.remote_addr is not None:
        sock.sendto(ROAD_LIMIT_SERVICE, (self.remote_addr[0], Port.BROADCAST_PORT))
    except Exception:
      pass

  def udp_recv(self, sock):
    ret = False
    try:
      ready = select.select([sock], [], [], 1.)
      ret = bool(ready[0])
      if ret:
        data, sender_addr = sock.recvfrom(8192)
        json_obj = json.loads(data.decode("utf-8", errors="ignore"))
        if not isinstance(json_obj, dict):
          raise ValueError("non-dict NDA packet")

        if 'request_gps' in json_obj:
          try:
            if _safe_int(json_obj['request_gps'], 0) == 1:
              self.remote_gps_addr = sender_addr
            else:
              self.remote_gps_addr = None
            ret = False
          except Exception:
            pass

        if 'echo' in json_obj:
          try:
            echo = json.dumps(json_obj["echo"])
            sock.sendto(echo.encode(), (sender_addr[0], Port.BROADCAST_PORT))
            ret = False
          except Exception:
            pass

        road_limit_in = extract_road_limit_dict(json_obj)
        traffic_signal_in = json_obj.get('traffic_signal') if isinstance(json_obj.get('traffic_signal'), dict) else None
        has_active_key = 'active' in json_obj
        is_nda_pkt = has_active_key or (road_limit_in is not None) or (traffic_signal_in is not None)

        now_mono = time.monotonic()
        with self.lock:
          if is_nda_pkt:
            self.remote_addr = sender_addr
            self.rx_packets += 1
            self.last_rx_mono = now_mono
            self.last_remote_ip = str(sender_addr[0])
            self.last_error_msg = ""

          explicit_inactive = False
          if has_active_key:
            try:
              act_val = _safe_int(json_obj['active'], 0)
              self.active = act_val
              self.last_updated_active = now_mono
              if act_val <= 0:
                explicit_inactive = True
                self.json_road_limit = None
                self.json_traffic_signal = None
                self.last_valid_data_mono = 0.0
            except Exception:
              pass

          if road_limit_in is not None and not explicit_inactive:
            self.json_road_limit = road_limit_in
            self.last_updated = now_mono
            self.last_updated_active = now_mono

          if traffic_signal_in is not None and not explicit_inactive:
            self.json_traffic_signal = traffic_signal_in
            self.last_updated = now_mono
            self.last_updated_active = now_mono

          if not explicit_inactive and has_external_navi_data(self.json_road_limit, self.json_traffic_signal):
            if self.active <= 0:
              self.active = NAVI_ACTIVE_EXTERNAL_NDA
              self.last_updated_active = now_mono
            if self.active in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA):
              self.last_valid_data_mono = now_mono

    except Exception as e:
      with self.lock:
        self.rx_errors += 1
        self.last_error_msg = str(e)[:120]

    return ret

  def check(self):
    now = time.monotonic()
    with self.lock:
      if now - self.last_updated > NDA_TIMEOUT_S:
        self.json_road_limit = None
        self.json_traffic_signal = None

      if now - self.last_updated_active > NDA_TIMEOUT_S:
        self.active = 0
        self.remote_addr = None
        self.last_valid_data_mono = 0.0

  def get_limit_val(self, key, default=None):
    return self.get_json_val(self.json_road_limit, key, default)

  def get_ts_val(self, key, default=None):
    return self.get_json_val(self.json_traffic_signal, key, default)

  def get_json_val(self, json_dict, key, default=None):
    try:
      if json_dict is not None and key in json_dict:
        return json_dict[key]
    except Exception:
      pass
    return default


def navi_gps_thread():
  naviGps = messaging.pub_sock('naviGps')
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    sock.bind(('0.0.0.0', 3931))
    while not terminate_flag.is_set():
      try:
        data, _ = sock.recvfrom(16)
        floats = struct.unpack('ffff', data)
        dat = messaging.new_message('naviGps', valid=True)
        dat.naviGps.latitude = floats[0]
        dat.naviGps.longitude = floats[1]
        dat.naviGps.heading = floats[2]
        dat.naviGps.speed = floats[3]
        naviGps.send(dat.to_bytes())
      except Exception:
        pass


def navi_obstacles_thread():
  naviObstacles = messaging.pub_sock('naviObstacles')
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    sock.bind(('0.0.0.0', 3932))
    while not terminate_flag.is_set():
      try:
        data, _ = sock.recvfrom(13 * 4 + 1)
        dat = messaging.new_message('naviObstacles', valid=True)
        if data[0] == 1:
          floats = struct.unpack('13f', data[1:])
          obstacle = {'valid': True, 'type': 0, 'obstacle': list(floats)}
          dat.naviObstacles.obstacles = [obstacle]
        else:
          dat.naviObstacles.obstacles = []
        naviObstacles.send(dat.to_bytes())
      except Exception:
        pass


def compute_fallback_obstacle(cam_type: int, distance: float, speed_ms: float) -> bytes:
  """Pure-Python 13-step MPC obstacle trajectory fallback when native nobsd is unavailable."""
  if cam_type == 22 and 0.0 < distance < 150.0 and speed_ms > 0.0:
    t_idxs = np.array([10.0 * ((i / 12.0) ** 2) for i in range(13)], dtype=np.float32)
    stop_margin = (speed_ms ** 2) / 5.0
    obs = distance + stop_margin + speed_ms * t_idxs
    return b'\x01' + struct.pack('13f', *obs.tolist())
  return b'\x00' + (b'\x00' * 52)


NOBSD_CLEAR_DIST = 99999.0


def send_obstacle(cam_type, distance, speed, v_ego, s, nobsd_running=True):
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    if nobsd_running:
      data_in_bytes = struct.pack('!iffff', int(cam_type), float(distance), float(speed), float(v_ego), float(s))
      sock.sendto(data_in_bytes, ('127.0.0.1', 3946))
    else:
      pkt = compute_fallback_obstacle(int(cam_type), float(distance), float(speed))
      sock.sendto(pkt, ('127.0.0.1', 3932))


def publish_thread(server):
  naviData = messaging.pub_sock('naviData')
  rk = Ratekeeper(3.0, print_delay_threshold=None)
  v_ego_q = deque(maxlen=3)
  rear_motion = RearCameraMotion()
  params = Params()
  last_param_mono = 0.0
  use_navi_auto_decel = True
  stock_bump_last_dist = 0
  stock_bump_last_mono = 0.0
  last_status_shm_mono = 0.0
  last_status_sig = None

  while not terminate_flag.is_set():
    server.check()
    now = time.monotonic()
    if (now - last_param_mono) >= 1.0:
      last_param_mono = now
      try:
        use_navi_auto_decel = params.get_bool("UseExternalNaviRoutes")
      except Exception:
        use_navi_auto_decel = True

    with server.lock:
      road_limit = dict(server.json_road_limit) if isinstance(server.json_road_limit, dict) else None
      traffic_signal = dict(server.json_traffic_signal) if isinstance(server.json_traffic_signal, dict) else None
      ext_active = int(server.active)
      last_updated = float(server.last_updated)
      last_valid_data_mono = float(server.last_valid_data_mono)
      v_ego_now = float(server.v_ego)
      car_nav_limit = int(server.car_nav_speed_limit)
      rx_packets = int(server.rx_packets)
      rx_errors = int(server.rx_errors)
      last_rx_mono = float(server.last_rx_mono)
      last_remote_ip = str(server.last_remote_ip)
      last_error_msg = str(server.last_error_msg)
      broadcast_count = int(server.broadcast_count)
      broadcast_ifaces = list(server.broadcast_ifaces)
      broadcast_gateways = list(server.broadcast_gateways)
      broadcast_addrs = list(server.broadcast_addrs)

    v_ego_q.append(v_ego_now)
    v_ego = mean(v_ego_q) if len(v_ego_q) > 0 else 0.0

    stock_backup_enabled = _is_stock_adasis_enabled()
    shm = read_ev4_adas_navi_shm() if stock_backup_enabled else None
    adasis = shm.get("adasis") if isinstance(shm, dict) and isinstance(shm.get("adasis"), dict) else None

    source, eff_active = resolve_navi_source(
      ext_active=ext_active,
      road_limit=road_limit,
      traffic_signal=traffic_signal,
      last_valid_data_mono=last_valid_data_mono,
      now=now,
      adasis=adasis,
      car_nav_speed_limit=car_nav_limit,
      stock_backup_enabled=stock_backup_enabled,
    )

    dat = messaging.new_message('naviData', valid=True)
    navi = dat.naviData
    navi.active = eff_active

    if source == "stock_adasis":
      adasis_d = adasis or {}
      adasis_lim = max(0, _safe_int(adasis_d.get("speed_limit_kph", 0)))
      is_highway = _safe_int(adasis_d.get("link_class", 0)) in (1, 2, 3)
      cam_speed = max(0, _safe_int(adasis_d.get("cam_speed_kph", 0)))
      cam_dist = max(0, min(32767, _safe_int(adasis_d.get("cam_dist_m", 0))))
      cam_kind = _safe_int(adasis_d.get("cam_kind", 0))
      cam_is_rear = bool(adasis_d.get("cam_is_rear", False))
      bump_dist = max(0, min(32767, _safe_int(adasis_d.get("bump_dist_m", 0))))
      sec_speed = max(0, _safe_int(adasis_d.get("section_speed_kph", 0)))
      sec_dist = max(0, min(32767, _safe_int(adasis_d.get("section_dist_m", 0))))

      navi.roadLimitSpeed = adasis_lim if adasis_lim > 0 else max(0, car_nav_limit)
      navi.isHighway = is_highway
      if cam_speed > 0 and cam_dist > 0:
        navi.camType = _adasis_cam_type(cam_kind, cam_is_rear)
        navi.camLimitSpeed = cam_speed
        navi.camLimitSpeedLeftDist = cam_dist
      elif bump_dist > 0 and not is_highway:
        navi.camType = 22
        navi.camLimitSpeed = 30
        navi.camLimitSpeedLeftDist = bump_dist
      else:
        navi.camType = 0
        navi.camLimitSpeed = 0
        navi.camLimitSpeedLeftDist = 0

      navi.sectionLimitSpeed = sec_speed if (sec_speed > 0 and sec_dist > 0) else 0
      navi.sectionLeftDist = sec_dist if (sec_speed > 0 and sec_dist > 0) else 0
      navi.sectionAvgSpeed = 0
      navi.sectionLeftTime = 0
      navi.sectionAdjustSpeed = False
      navi.camSpeedFactor = CAMERA_SPEED_FACTOR
      navi.currentRoadName = ""
      navi.isNda2 = False
      navi.camRearPassed = False
      navi.ts = {
        'isGreenLightOn': False,
        'isLeftLightOn': False,
        'isRedLightOn': False,
        'greenLightRemainTime': 0,
        'leftLightRemainTime': 0,
        'redLightRemainTime': 0,
        'distance': 0,
      }
      rear_motion.key = None
      if navi.camType == 22 and navi.camLimitSpeedLeftDist > 0:
        if navi.camLimitSpeedLeftDist != stock_bump_last_dist or stock_bump_last_mono <= 0.0:
          stock_bump_last_dist = int(navi.camLimitSpeedLeftDist)
          stock_bump_last_mono = now
          s_obs = 0.0
        else:
          s_obs = max((now - stock_bump_last_mono) * max(v_ego, 0.0), 0.0)
      else:
        stock_bump_last_dist = 0
        stock_bump_last_mono = 0.0
        # Flush any latched speed-bump obstacle inside native nobsd immediately.
        s_obs = NOBSD_CLEAR_DIST
    else:
      stock_bump_last_dist = 0
      stock_bump_last_mono = 0.0
      rl_d = road_limit or {}
      ts_d = traffic_signal or {}
      navi.roadLimitSpeed = _safe_int(rl_d.get("road_limit_speed", 0))
      if navi.roadLimitSpeed <= 0:
        adasis_lim_fb = max(0, _safe_int((adasis or {}).get("speed_limit_kph", 0))) if stock_backup_enabled else 0
        if adasis_lim_fb > 0:
          navi.roadLimitSpeed = adasis_lim_fb
        elif (eff_active == NAVI_ACTIVE_NONE or stock_backup_enabled) and car_nav_limit > 0:
          navi.roadLimitSpeed = int(car_nav_limit)
      navi.isHighway = bool(rl_d.get("is_highway", False))
      navi.camType = _safe_int(rl_d.get("cam_type", 0))
      navi.camLimitSpeed = _safe_int(rl_d.get("cam_limit_speed", 0))
      navi.sectionLimitSpeed = _safe_int(rl_d.get("section_limit_speed", 0))
      navi.sectionLeftDist = _safe_int(rl_d.get("section_left_dist", 0))
      navi.sectionAvgSpeed = _safe_int(rl_d.get("section_avg_speed", 0))
      navi.sectionLeftTime = _safe_int(rl_d.get("section_left_time", 0))
      navi.sectionAdjustSpeed = bool(rl_d.get("section_adjust_speed", False))
      navi.camSpeedFactor = _safe_float(rl_d.get("cam_speed_factor", CAMERA_SPEED_FACTOR), CAMERA_SPEED_FACTOR)
      navi.currentRoadName = str(rl_d.get("current_road_name", "") or "")
      navi.isNda2 = bool(rl_d.get("is_nda2", False))

      navi.ts = {
        'isGreenLightOn': bool(ts_d.get("isGreenLightOn", False)),
        'isLeftLightOn': bool(ts_d.get("isLeftLightOn", False)),
        'isRedLightOn': bool(ts_d.get("isRedLightOn", False)),
        'greenLightRemainTime': _safe_int(ts_d.get("greenLightRemainTime", 0)),
        'leftLightRemainTime': _safe_int(ts_d.get("leftLightRemainTime", 0)),
        'redLightRemainTime': _safe_int(ts_d.get("redLightRemainTime", 0)),
        'distance': _safe_int(ts_d.get("distance", 0)),
      }

      t = max(now - last_updated, 0.0)
      s = t * max(v_ego, 0.0)
      navi.camLimitSpeedLeftDist, navi.camRearPassed = rear_motion.update(
        navi.camType, rl_d.get("cam_limit_speed_left_dist", 0),
        rl_d.get("cam_rear_hold_dist"), rl_d.get("cam_distance_id"),
        last_updated, now, rl_d.get("cam_distance_age", 0.), v_ego)
      if navi.sectionLeftDist > 0:
        navi.sectionLeftDist = int(max(navi.sectionLeftDist - s, 0))
      s_obs = s if (source == "external" and navi.camType == 22 and navi.camLimitSpeedLeftDist > 0) else (
        s if (source == "external" and s > 0.0) else NOBSD_CLEAR_DIST
      )

    if use_navi_auto_decel:
      if navi.camType == 22 and navi.camLimitSpeedLeftDist > 0:
        send_obstacle(navi.camType, navi.camLimitSpeedLeftDist, navi.camLimitSpeed / 3.6, v_ego, s_obs, server.nobsd_running)
      else:
        send_obstacle(0, 0, 0.0, v_ego, NOBSD_CLEAR_DIST, server.nobsd_running)
    else:
      send_obstacle(0, 0, 0.0, v_ego, NOBSD_CLEAR_DIST, server.nobsd_running)

    naviData.send(dat.to_bytes())

    nda_linked = ext_active in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA)
    if source == "external":
      fb_reason = "ok"
    elif source == "external_standby":
      fb_reason = "nda_connected_empty_data"
    elif source == "stock_adasis":
      fb_reason = "nda_empty_fallback_stock" if nda_linked else "nda_no_udp_fallback_stock"
    else:
      fb_reason = "waiting_udp_and_stock"
    status_sig = (source, eff_active, fb_reason, last_remote_ip, int(navi.roadLimitSpeed), int(navi.camLimitSpeed))
    if (now - last_status_shm_mono) >= 1.0 or status_sig != last_status_sig:
      last_status_shm_mono = now
      last_status_sig = status_sig
      rl_diag = road_limit or {}
      write_navi_nda_status_shm({
        "updated_wall": time.time(),
        "source": source,
        "active": int(eff_active),
        "ext_active": int(ext_active),
        "nda_connected": bool(nda_linked),
        "fallback_reason": fb_reason,
        "remote_ip": last_remote_ip,
        "rx_packets": rx_packets,
        "rx_errors": rx_errors,
        "last_rx_age_s": round(max(0.0, now - last_rx_mono), 1) if last_rx_mono > 0.0 else None,
        "last_valid_age_s": round(max(0.0, now - last_valid_data_mono), 1) if last_valid_data_mono > 0.0 else None,
        "last_error": last_error_msg,
        "broadcast_count": broadcast_count,
        "broadcast_ifaces": broadcast_ifaces,
        "broadcast_gateways": broadcast_gateways,
        "broadcast_addrs": broadcast_addrs,
        "ext_road_limit_kph": _safe_int(rl_diag.get("road_limit_speed", 0)),
        "ext_cam_kph": _safe_int(rl_diag.get("cam_limit_speed", 0)),
        "ext_cam_dist_m": _safe_int(rl_diag.get("cam_limit_speed_left_dist", 0)),
        "ext_cam_type": _safe_int(rl_diag.get("cam_type", 0)),
        "ext_road_name": str(rl_diag.get("current_road_name", "") or ""),
        "ext_is_nda2": bool(rl_diag.get("is_nda2", False)),
        "pub_road_limit_kph": int(navi.roadLimitSpeed),
        "pub_cam_kph": int(navi.camLimitSpeed),
        "pub_cam_dist_m": int(navi.camLimitSpeedLeftDist),
        "pub_cam_type": int(navi.camType),
      })

    rk.keep_time()


def main():
  try:
    set_core_affinity([0, 1, 2, 3])
  except Exception:
    pass

  server = NaviServer()

  navi_gps = Thread(target=navi_gps_thread, daemon=True)
  navi_gps.start()

  navi_obstacles = Thread(target=navi_obstacles_thread, daemon=True)
  navi_obstacles.start()

  navi_data = Thread(target=publish_thread, args=[server], daemon=True)
  navi_data.start()

  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    try:
      sock.bind(('0.0.0.0', Port.RECEIVE_PORT))
      sock.setblocking(True)
      while not terminate_flag.is_set():
        server.udp_recv(sock)
        server.send_sdp(sock)
    except Exception as e:
      server.last_exception = e


class SpeedLimiter:
  __instance = None

  @classmethod
  def __getInstance(cls):
    return cls.__instance

  @classmethod
  def instance(cls):
    cls.__instance = cls()
    cls.instance = cls.__getInstance
    return cls.__instance

  def __init__(self):
    self.slowing_down = False
    self.started_dist = 0
    self.last_limit_speed_left_dist = 0
    self.rear_passed = False

    self.sock = messaging.sub_sock("naviData", conflate=True)
    self.naviData = None
    self.logMonoTime = 0

    self._params = Params()
    self.haptic_feedback_speed_camera = self._params.get_bool('HapticFeedbackWhenSpeedCamera')
    self._last_haptic_param_mono = time.monotonic()
    self.prev_active_cam = False
    self.active_cam = False
    self.active_cam_time = time.monotonic()
    self.active_cam_end_time = 0

  def reset_decel(self):
    self.slowing_down = False
    self.started_dist = 0
    self.last_limit_speed_left_dist = 0
    self.rear_passed = False

  def recv(self):
    try:
      dat = messaging.recv_sock(self.sock, wait=False)
      if dat is not None:
        self.logMonoTime = dat.logMonoTime * 1e-9
        self.naviData = dat.naviData
    except Exception:
      pass
    if self.naviData is not None and time.monotonic() - self.logMonoTime > 3.:
      self.naviData = None
      self.reset_decel()
      self.active_cam = self.prev_active_cam = False
      self.active_cam_end_time = 0

  def _is_external_active(self):
    if self.naviData is None:
      return False
    return _safe_int(getattr(self.naviData, "active", 0), 0) in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA)

  def _get_stock_adasis(self):
    if self._is_external_active():
      return None
    if not _is_stock_adasis_enabled():
      return None
    shm = read_ev4_adas_navi_shm()
    if not isinstance(shm, dict):
      return None
    adasis = shm.get("adasis")
    if isinstance(adasis, dict) and adasis.get("available"):
      return adasis
    return None

  def get_active(self):
    self.recv()
    if self.naviData is not None:
      act = _safe_int(getattr(self.naviData, "active", 0), 0)
      if act > 0:
        return act
    if self._get_stock_adasis() is not None:
      return NAVI_ACTIVE_STOCK_ADASIS
    return 0

  def get_cam_active(self):
    self.recv()
    if self._is_external_active():
      return bool(self.naviData.camLimitSpeedLeftDist > 0 or self.naviData.sectionLeftDist > 0)
    adasis = self._get_stock_adasis()
    if adasis is not None:
      return bool(
        (adasis.get("cam_speed_kph", 0) > 0 and adasis.get("cam_dist_m", 0) > 0) or
        adasis.get("bump_dist_m", 0) > 0 or
        (adasis.get("section_speed_kph", 0) > 0 and adasis.get("section_dist_m", 0) > 0)
      )
    if self.naviData is not None and _is_stock_adasis_enabled() and _safe_int(getattr(self.naviData, "active", 0), 0) == NAVI_ACTIVE_STOCK_ADASIS:
      return bool(self.naviData.camLimitSpeedLeftDist > 0 or self.naviData.sectionLeftDist > 0)
    return False

  def get_cam_alert(self):
    self.recv()
    now = time.monotonic()
    if (now - self._last_haptic_param_mono) >= 1.0:
      self._last_haptic_param_mono = now
      try:
        self.haptic_feedback_speed_camera = self._params.get_bool('HapticFeedbackWhenSpeedCamera')
      except Exception:
        pass

    cam_detected = False
    if self._is_external_active():
      cam_detected = bool(self.naviData.camLimitSpeed > 0 and self.naviData.camLimitSpeedLeftDist > 0)
    else:
      adasis = self._get_stock_adasis()
      if adasis is not None:
        is_highway = _safe_int(adasis.get("link_class", 0)) in (1, 2, 3)
        cam_detected = bool(
          (_safe_int(adasis.get("cam_speed_kph", 0)) > 0 and _safe_float(adasis.get("cam_dist_m", 0.0)) > 0.0) or
          (_safe_float(adasis.get("bump_dist_m", 0.0)) > 0.0 and not is_highway)
        )
      elif self.naviData is not None and _is_stock_adasis_enabled() and _safe_int(getattr(self.naviData, "active", 0), 0) == NAVI_ACTIVE_STOCK_ADASIS:
        cam_detected = bool(self.naviData.camLimitSpeed > 0 and self.naviData.camLimitSpeedLeftDist > 0)

    self.active_cam = cam_detected
    if self.haptic_feedback_speed_camera:
      if self.prev_active_cam != self.active_cam:
        self.prev_active_cam = self.active_cam
        if self.active_cam and now - self.active_cam_time > 10.0:
          self.active_cam_end_time = now + 1.5
          self.active_cam_time = now

      if self.active_cam_end_time - now > 0:
        return True
    else:
      self.prev_active_cam = self.active_cam
      self.active_cam_end_time = 0

    return False

  def get_road_limit_speed(self):
    self.recv()
    if self._is_external_active() and self.naviData.roadLimitSpeed > 0:
      return int(self.naviData.roadLimitSpeed)
    adasis = self._get_stock_adasis()
    if adasis is not None:
      lim = _safe_int(adasis.get("speed_limit_kph", 0))
      if lim > 0:
        return lim
    if self.naviData is not None and self.naviData.roadLimitSpeed > 0:
      return int(self.naviData.roadLimitSpeed)
    return 0

  def _get_max_speed_from_adasis(self, adasis, cluster_speed, is_metric):
    is_highway = int(adasis.get("link_class") or 0) in (1, 2, 3)
    cam_speed = int(adasis.get("cam_speed_kph") or 0)
    cam_dist = float(adasis.get("cam_dist_m") or 0.0)
    cam_kind = _safe_int(adasis.get("cam_kind", 0))
    cam_is_rear = bool(adasis.get("cam_is_rear", False))
    bump_dist = float(adasis.get("bump_dist_m") or 0.0)
    sec_speed = int(adasis.get("section_speed_kph") or 0)
    sec_dist = float(adasis.get("section_dist_m") or 0.0)

    cam_type = 0
    if cam_speed > 0 and cam_dist > 0:
      cam_type = _adasis_cam_type(cam_kind, cam_is_rear)
      limit_kph = cam_speed
      left_dist = cam_dist
      factor = CAMERA_SPEED_FACTOR
    elif bump_dist > 0 and not is_highway:
      cam_type = 22
      limit_kph = 30
      left_dist = bump_dist
      factor = 1.0
    elif sec_speed > 0 and sec_dist > 0:
      cam_type = 4
      if not self.slowing_down:
        self.slowing_down = True
        first_started = True
      else:
        first_started = False
      lim_clu = sec_speed if is_metric else sec_speed * CV.KPH_TO_MPH
      return lim_clu * CAMERA_SPEED_FACTOR, lim_clu, sec_dist, first_started, cam_type, "ADASIS_SEC"
    else:
      self.slowing_down = False
      return 0, 0, 0, False, 0, ""

    limit_clu = limit_kph if is_metric else limit_kph * CV.KPH_TO_MPH
    v_ego = cluster_speed * (CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS)
    diff_speed = cluster_speed - (limit_clu * factor)
    safe_dist = v_ego * (4.0 if cam_type == 22 else 7.0)
    starting_dist = v_ego * (8.0 if cam_type == 22 else 25.0)

    if self.slowing_down and self.last_limit_speed_left_dist - left_dist < -(v_ego * 5.0):
      self.slowing_down = False

    if self.slowing_down or left_dist < starting_dist:
      if not self.slowing_down:
        self.started_dist = left_dist
        self.slowing_down = True
        first_started = True
      else:
        first_started = False
      td = self.started_dist - safe_dist
      d = left_dist - safe_dist
      pp = ((d / td) ** 0.6) if (d > 0.0 and td > 0.0 and diff_speed > 0.0) else 0.0
      self.last_limit_speed_left_dist = left_dist
      return limit_clu * factor + int(pp * diff_speed), limit_clu, left_dist, first_started, cam_type, "ADASIS"

    self.slowing_down = False
    return 0, limit_clu, left_dist, False, cam_type, "ADASIS"

  def get_max_speed(self, cluster_speed, is_metric):
    log = ""
    self.recv()

    if not self._is_external_active():
      adasis = self._get_stock_adasis()
      if adasis is not None:
        return self._get_max_speed_from_adasis(adasis, cluster_speed, is_metric)
      if self.naviData is None or not _is_stock_adasis_enabled() or _safe_int(getattr(self.naviData, "active", 0), 0) != NAVI_ACTIVE_STOCK_ADASIS:
        self.slowing_down = False
        return 0, 0, 0, False, 0, ""

    try:
      is_highway = self.naviData.isHighway
      cam_type = int(self.naviData.camType)
      cam_limit_speed_left_dist = self.naviData.camLimitSpeedLeftDist
      cam_limit_speed = self.naviData.camLimitSpeed
      rear_passed = self.naviData.camRearPassed
      if self.rear_passed and not rear_passed:
        self.slowing_down = False
      self.rear_passed = rear_passed

      section_limit_speed = self.naviData.sectionLimitSpeed
      section_left_dist = self.naviData.sectionLeftDist
      section_avg_speed = self.naviData.sectionAvgSpeed
      section_adjust_speed = self.naviData.sectionAdjustSpeed

      camSpeedFactor = clip(self.naviData.camSpeedFactor, 1.0, 1.1)

      if is_highway is not None:
        if is_highway:
          MIN_LIMIT = 40
          MAX_LIMIT = 120
        else:
          MIN_LIMIT = 20
          MAX_LIMIT = 100
      else:
        MIN_LIMIT = 20
        MAX_LIMIT = 120

      if cam_type == 22:  # speed bump
        MIN_LIMIT = 10
        if cam_limit_speed is None or cam_limit_speed <= 0:
          cam_limit_speed = 30

      if cam_limit_speed_left_dist is not None and cam_limit_speed is not None and cam_limit_speed_left_dist > 0:
        if rear_passed and MIN_LIMIT <= cam_limit_speed <= MAX_LIMIT:
          first_started = not self.slowing_down
          self.slowing_down = True
          self.last_limit_speed_left_dist = cam_limit_speed_left_dist
          return cam_limit_speed * camSpeedFactor, cam_limit_speed, cam_limit_speed_left_dist, \
                 first_started, cam_type, log

        v_ego = cluster_speed * (CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS)
        diff_speed = cluster_speed - (cam_limit_speed * camSpeedFactor)

        if cam_type == 22:
          safe_dist = v_ego * 4.
          starting_dist = v_ego * 8.
        else:
          safe_dist = v_ego * 7.
          starting_dist = v_ego * 30.

        if self.slowing_down and self.last_limit_speed_left_dist - cam_limit_speed_left_dist < -(v_ego * 5):
          self.slowing_down = False

        if MIN_LIMIT <= cam_limit_speed <= MAX_LIMIT and (self.slowing_down or cam_limit_speed_left_dist < starting_dist):
          if not self.slowing_down:
            self.started_dist = cam_limit_speed_left_dist
            self.slowing_down = True
            first_started = True
          else:
            first_started = False

          td = self.started_dist - safe_dist
          d = cam_limit_speed_left_dist - safe_dist

          if d > 0. and td > 0. and diff_speed > 0. and (section_left_dist is None or section_left_dist < 10 or cam_type in (2, 86, 88)):
            pp = (d / td) ** 0.6
          else:
            pp = 0

          self.last_limit_speed_left_dist = cam_limit_speed_left_dist
          return cam_limit_speed * camSpeedFactor + int(pp * diff_speed), \
                 cam_limit_speed, cam_limit_speed_left_dist, first_started, cam_type, log

        self.slowing_down = False
        return 0, cam_limit_speed, cam_limit_speed_left_dist, False, cam_type, log

      elif section_left_dist is not None and section_limit_speed is not None and section_left_dist > 0:
        if MIN_LIMIT <= section_limit_speed <= MAX_LIMIT:
          if not self.slowing_down:
            self.slowing_down = True
            first_started = True
          else:
            first_started = False

          speed_diff = 0
          if section_adjust_speed:
            speed_diff = (section_limit_speed - section_avg_speed) / 2.
            speed_diff *= interp(section_left_dist, [500, 1000], [0., 1.])

          return section_limit_speed * camSpeedFactor + speed_diff, section_limit_speed, section_left_dist, first_started, cam_type, log

        self.slowing_down = False
        return 0, section_limit_speed, section_left_dist, False, cam_type, log

    except Exception as e:
      log = "Ex: " + str(e)

    self.slowing_down = False
    return 0, 0, 0, False, 0, log


def signal_handler(sig, frame):
  terminate_flag.set()
  sys.exit(0)


if __name__ == "__main__":
  signal.signal(signal.SIGINT, signal_handler)
  main()
