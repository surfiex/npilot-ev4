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
terminate_flag = threading.Event()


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
    self.last_updated = 0
    self.last_updated_active = 0
    self.last_exception = None
    self.lock = threading.Lock()
    self.remote_addr = None

    self.remote_gps_addr = None
    self.last_time_location = 0
    self.nobsd_running = False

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
    self.location = None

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
        if self.sm.updated['gpsLocationExternal']:
          self.location = self.sm['gpsLocationExternal']

        if self.location is not None:
          json_location = json.dumps({"location": [
            self.location.latitude,
            self.location.longitude,
            self.location.altitude,
            self.location.speed,
            self.location.bearingDeg,
            self.location.horizontalAccuracy,
            self.location.unixTimestampMillis,
            self.location.verticalAccuracy,
            self.location.bearingAccuracyDeg,
            self.location.speedAccuracy,
          ]})

          address = (self.remote_gps_addr[0], Port.LOCATION_PORT)
          self.gps_socket.sendto(json_location.encode(), address)
    except Exception:
      self.remote_gps_addr = None

  def get_broadcast_address(self):
    if fcntl is None:
      return None
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        ip = fcntl.ioctl(
          s.fileno(),
          0x8919,
          struct.pack('256s', 'wlan0'.encode('utf-8'))
        )[20:24]
        return socket.inet_ntoa(ip)
    except Exception:
      return None

  def broadcast_thread(self):
    broadcast_address = None
    frame = 0

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      try:
        while not terminate_flag.is_set():
          try:
            if broadcast_address is None or frame % 10 == 0:
              broadcast_address = self.get_broadcast_address()

            if broadcast_address is not None and self.remote_addr is None:
              msg = ROAD_LIMIT_SERVICE
              for i in range(1, 255):
                ip_tuple = socket.inet_aton(broadcast_address)
                new_ip = ip_tuple[:-1] + bytes([i])
                address = (socket.inet_ntoa(new_ip), Port.BROADCAST_PORT)
                sock.sendto(msg, address)
          except Exception:
            pass

          time.sleep(5.)
          frame += 1
      except Exception:
        pass

  def update_thread(self, sm):
    rk = Ratekeeper(10, print_delay_threshold=None)

    while not terminate_flag.is_set():
      sm.update(0)

      if sm.updated['carState']:
        v_ego = sm['carState'].vEgo
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
          data_in_bytes = struct.pack('!f', v_ego)
          sock.sendto(data_in_bytes, ('127.0.0.1', 3847))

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
        data, self.remote_addr = sock.recvfrom(2048)
        json_obj = json.loads(data.decode())

        if 'request_gps' in json_obj:
          try:
            if json_obj['request_gps'] == 1:
              self.remote_gps_addr = self.remote_addr
            else:
              self.remote_gps_addr = None
            ret = False
          except Exception:
            pass

        if 'echo' in json_obj:
          try:
            echo = json.dumps(json_obj["echo"])
            sock.sendto(echo.encode(), (self.remote_addr[0], Port.BROADCAST_PORT))
            ret = False
          except Exception:
            pass

        with self.lock:
          try:
            if 'active' in json_obj:
              self.active = json_obj['active']
              self.last_updated_active = time.monotonic()
          except Exception:
            pass

          if 'road_limit' in json_obj:
            self.json_road_limit = json_obj['road_limit']
            self.last_updated = time.monotonic()

          if 'traffic_signal' in json_obj:
            self.json_traffic_signal = json_obj['traffic_signal']

    except Exception:
      with self.lock:
        self.json_road_limit = None
        self.json_traffic_signal = None

    return ret

  def check(self):
    now = time.monotonic()
    with self.lock:
      if now - self.last_updated > 6.:
        self.json_road_limit = None
        self.json_traffic_signal = None

      if now - self.last_updated_active > 6.:
        self.active = 0
        self.remote_addr = None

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
    obs = distance + speed_ms * t_idxs
    return b'\x01' + struct.pack('13f', *obs.tolist())
  return b'\x00' + (b'\x00' * 52)


def send_obstacle(cam_type, distance, speed, v_ego, s, nobsd_running=True):
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    if nobsd_running:
      data_in_bytes = struct.pack('!iffff', int(cam_type), float(distance), float(speed), float(v_ego), float(s))
      sock.sendto(data_in_bytes, ('127.0.0.1', 3946))
    else:
      pkt = compute_fallback_obstacle(int(cam_type), float(distance), float(speed))
      sock.sendto(pkt, ('127.0.0.1', 3932))


def publish_thread(server):
  sm = server.sm
  naviData = messaging.pub_sock('naviData')
  rk = Ratekeeper(3.0, print_delay_threshold=None)
  v_ego_q = deque(maxlen=3)
  rear_motion = RearCameraMotion()

  while not terminate_flag.is_set():
    server.check()
    with server.lock:
      road_limit = server.json_road_limit or {}
      traffic_signal = server.json_traffic_signal or {}
      active = server.active
      last_updated = server.last_updated
    dat = messaging.new_message('naviData', valid=True)
    navi = dat.naviData
    navi.active = active
    navi.roadLimitSpeed = road_limit.get("road_limit_speed", 0)
    if not active and sm['carState'].exState.navSpeedLimit > 0:
      navi.roadLimitSpeed = int(sm['carState'].exState.navSpeedLimit)
    navi.isHighway = road_limit.get("is_highway", False)
    navi.camType = road_limit.get("cam_type", 0)
    navi.camLimitSpeed = road_limit.get("cam_limit_speed", 0)
    navi.sectionLimitSpeed = road_limit.get("section_limit_speed", 0)
    navi.sectionLeftDist = road_limit.get("section_left_dist", 0)
    navi.sectionAvgSpeed = road_limit.get("section_avg_speed", 0)
    navi.sectionLeftTime = road_limit.get("section_left_time", 0)
    navi.sectionAdjustSpeed = road_limit.get("section_adjust_speed", False)
    navi.camSpeedFactor = road_limit.get("cam_speed_factor", CAMERA_SPEED_FACTOR)
    navi.currentRoadName = road_limit.get("current_road_name", "")
    navi.isNda2 = road_limit.get("is_nda2", False)

    navi.ts = {
      'isGreenLightOn': traffic_signal.get("isGreenLightOn", False),
      'isLeftLightOn': traffic_signal.get("isLeftLightOn", False),
      'isRedLightOn': traffic_signal.get("isRedLightOn", False),
      'greenLightRemainTime': traffic_signal.get("greenLightRemainTime", 0),
      'leftLightRemainTime': traffic_signal.get("leftLightRemainTime", 0),
      'redLightRemainTime': traffic_signal.get("redLightRemainTime", 0),
      'distance': traffic_signal.get("distance", 0),
    }

    if sm.updated['carState']:
      v_ego_q.append(sm['carState'].vEgo)

    v_ego = mean(v_ego_q) if len(v_ego_q) > 0 else 0.
    now = time.monotonic()
    t = now - last_updated
    s = t * v_ego

    navi.camLimitSpeedLeftDist, navi.camRearPassed = rear_motion.update(
      navi.camType, road_limit.get("cam_limit_speed_left_dist", 0),
      road_limit.get("cam_rear_hold_dist"), road_limit.get("cam_distance_id"),
      last_updated, now, road_limit.get("cam_distance_age", 0.), v_ego)
    if navi.sectionLeftDist > 0:
      navi.sectionLeftDist = int(max(navi.sectionLeftDist - s, 0))

    send_obstacle(navi.camType, navi.camLimitSpeedLeftDist, navi.camLimitSpeed / 3.6, v_ego, s, server.nobsd_running)

    naviData.send(dat.to_bytes())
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

    self.sock = messaging.sub_sock("naviData")
    self.naviData = None
    self.logMonoTime = 0

    self.haptic_feedback_speed_camera = Params().get_bool('HapticFeedbackWhenSpeedCamera')
    self.prev_active_cam = False
    self.active_cam = False
    self.active_cam_time = time.monotonic()
    self.active_cam_end_time = 0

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
      self.slowing_down = False
      self.started_dist = 0
      self.last_limit_speed_left_dist = 0
      self.rear_passed = False
      self.active_cam = self.prev_active_cam = False
      self.active_cam_end_time = 0

  def _get_stock_adasis(self):
    if self.naviData is not None and getattr(self.naviData, "active", 0):
      return None
    try:
      if float(ntune_scc_get("ev4StockAdasisLimit")) < 0.5:
        return None
    except Exception:
      pass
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
      return self.naviData.active
    return 0

  def get_cam_active(self):
    self.recv()
    if self.naviData is not None and self.naviData.active:
      return bool(self.naviData.camLimitSpeedLeftDist > 0 or self.naviData.sectionLeftDist > 0)
    adasis = self._get_stock_adasis()
    if adasis is not None:
      return bool(
        (adasis.get("cam_speed_kph", 0) > 0 and adasis.get("cam_dist_m", 0) > 0) or
        adasis.get("bump_dist_m", 0) > 0 or
        (adasis.get("section_speed_kph", 0) > 0 and adasis.get("section_dist_m", 0) > 0)
      )
    return False

  def get_cam_alert(self):
    self.recv()
    if self.naviData is not None:
      left_dist = self.naviData.camLimitSpeedLeftDist
      limit_speed = self.naviData.camLimitSpeed
      self.active_cam = limit_speed > 0 and left_dist > 0

      if self.haptic_feedback_speed_camera:
        now = time.monotonic()
        if self.prev_active_cam != self.active_cam:
          self.prev_active_cam = self.active_cam
          if self.active_cam and now - self.active_cam_time > 10.0:
            self.active_cam_end_time = now + 1.5
            self.active_cam_time = now

        if self.active_cam_end_time - time.monotonic() > 0:
          return True

    return False

  def get_road_limit_speed(self):
    if self.naviData is not None and time.monotonic() - self.logMonoTime <= 3. and self.naviData.roadLimitSpeed > 0:
      return self.naviData.roadLimitSpeed
    adasis = self._get_stock_adasis()
    if adasis is not None:
      return int(adasis.get("speed_limit_kph") or 0)
    return 0

  def _get_max_speed_from_adasis(self, adasis, cluster_speed, is_metric):
    is_highway = int(adasis.get("link_class") or 0) in (1, 2, 3)
    cam_speed = int(adasis.get("cam_speed_kph") or 0)
    cam_dist = float(adasis.get("cam_dist_m") or 0.0)
    bump_dist = float(adasis.get("bump_dist_m") or 0.0)
    sec_speed = int(adasis.get("section_speed_kph") or 0)
    sec_dist = float(adasis.get("section_dist_m") or 0.0)

    cam_type = 0
    if cam_speed > 0 and cam_dist > 0:
      cam_type = 1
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

    if self.naviData is None or not getattr(self.naviData, "active", 0):
      adasis = self._get_stock_adasis()
      if adasis is not None:
        return self._get_max_speed_from_adasis(adasis, cluster_speed, is_metric)
      if self.naviData is None:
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
