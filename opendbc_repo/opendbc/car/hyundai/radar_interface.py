import math
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import DBC, HyundaiFlags
from opendbc.car.interfaces import RadarInterfaceBase
from openpilot.common.numpy_fast import clip
from openpilot.selfdrive.controls.neokii.cruise_state_manager import is_radar_disabler

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32


def get_radar_can_parser(CP):
  if Bus.radar in DBC[CP.carFingerprint] and (CP.flags & HyundaiFlags.CANFD or is_radar_disabler(CP)):
    messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
    return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)
  if CP.flags & HyundaiFlags.CANFD:
    if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC or CP.sccBus == 2 or not CP.openpilotLongitudinalControl:
      scc_bus = CanBus(CP).CAM if (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC or CP.sccBus == 2) else CanBus(CP).ECAN
      return CANParser(DBC[CP.carFingerprint][Bus.pt], [("SCC_CONTROL", 50)], scc_bus)
    return None
  if is_radar_disabler(CP):
    return None
  return CANParser(DBC[CP.carFingerprint][Bus.pt], [("SCC11", 50)], CP.sccBus)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.mando_tracks = bool(Bus.radar in DBC[CP.carFingerprint] and (CP.flags & HyundaiFlags.CANFD or is_radar_disabler(CP)))
    self.canfd_scc = bool(not self.mando_tracks and (CP.flags & HyundaiFlags.CANFD))
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
    if self.mando_tracks:
      self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1
    elif self.canfd_scc:
      self.trigger_msg = 0x1A0
    else:
      self.trigger_msg = 0x420
    self.prev_dist = 0.0

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.mando_tracks:
      for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
        msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

        if addr not in self.pts:
          self.pts[addr] = structs.RadarData.RadarPoint()
          self.pts[addr].trackId = self.track_id
          self.track_id += 1

        valid = msg['STATE'] in (3, 4)
        if valid:
          azimuth = math.radians(msg['AZIMUTH'])
          self.pts[addr].dRel = math.cos(azimuth) * msg['LONG_DIST']
          self.pts[addr].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
          self.pts[addr].vRel = msg['REL_SPEED']
        else:
          del self.pts[addr]

      ret.points = list(self.pts.values())
      return ret

    if self.canfd_scc:
      msg = rcp.vl["SCC_CONTROL"]
      dist = msg["ACC_ObjDist"]
      valid = (0.0 < dist < 204.0) and (msg["SCC_ObjSta"] > 0 or dist < 150.0)
      if valid:
        if abs(dist - self.prev_dist) > clip(dist / 20., 1., 5.):
          self.pts.clear()
        self.prev_dist = dist

        target_id = 0
        if target_id not in self.pts:
          self.pts[target_id] = structs.RadarData.RadarPoint()
          self.pts[target_id].trackId = self.track_id
          self.track_id += 1

        self.pts[target_id].dRel = dist
        self.pts[target_id].yRel = -msg["ACC_ObjLatPos"]
        self.pts[target_id].vRel = msg["ACC_ObjRelSpd"]
      else:
        self.pts.clear()

      ret.points = list(self.pts.values())
      return ret

    valid = rcp.vl["SCC11"]['ACC_ObjStatus']
    if valid:
      dist = rcp.vl["SCC11"]['ACC_ObjDist']
      if abs(dist - self.prev_dist) > clip(dist / 20., 1., 5.):
        self.pts.clear()
      self.prev_dist = dist

      target_id = 0
      if target_id not in self.pts:
        self.pts[target_id] = structs.RadarData.RadarPoint()
        self.pts[target_id].trackId = self.track_id
        self.track_id += 1

      self.pts[target_id].dRel = dist
      self.pts[target_id].yRel = -rcp.vl["SCC11"]['ACC_ObjLatPos']
      self.pts[target_id].vRel = rcp.vl["SCC11"]['ACC_ObjRelSpd']
    else:
      self.pts.clear()

    ret.points = list(self.pts.values())
    return ret
