import math
import time
import numpy as np
import raylib_nb as rl
from dataclasses import dataclass
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA, SIDE_PANEL_WIDTH, glow_highlight_texture
from openpilot.selfdrive.ui.mici.onroad.confidence_ball import SHADOW_ALPHA, SHADOW_OFFSET, SHADOW_SIGMA
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade, lerp_color
from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus, ChestnutState
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import FirstOrderFilter

try:
  from openpilot.selfdrive.controls.neokii.cits_traffic_light import read_cits_stop_status_shm
except Exception:
  def read_cits_stop_status_shm(*_args, **_kwargs):
    return None

try:
  from opendbc.car.hyundai.spas import read_ev4_atc_status_shm
except Exception:
  def read_ev4_atc_status_shm(*_args, **_kwargs):
    return None

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args, **_kwargs):
    return None

try:
  from openpilot.selfdrive.controls.neokii.navi_controller import read_navi_nda_status_shm
except Exception:
  def read_navi_nda_status_shm(*_args, **_kwargs):
    return None

try:
  from openpilot.selfdrive.controls.ntune import ntune_common_get
except Exception:
  def ntune_common_get(_key: str) -> float:
    return 0.0


# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'

SET_SPEED_PERSISTENCE = 2.5  # seconds
WHEEL_SIZE = 52
WHEEL_COMPACT_SIZE = 44
WHEEL_WHITE = rl.Color(255, 255, 255, 255)
WHEEL_GREEN = rl.Color(0, 255, 64, 255)
WHEEL_ORANGE = rl.Color(255, 115, 0, 255)

REAR_CAMERA_TYPES = {75, 76, 86, 87, 88, 89}

GEAR_LABELS = {
  int(car.CarState.GearShifter.park): "P",
  int(car.CarState.GearShifter.reverse): "R",
  int(car.CarState.GearShifter.neutral): "N",
  int(car.CarState.GearShifter.drive): "D",
  int(car.CarState.GearShifter.sport): "S",
  int(car.CarState.GearShifter.low): "L",
  int(car.CarState.GearShifter.brake): "B",
  int(car.CarState.GearShifter.eco): "E",
  int(car.CarState.GearShifter.manumatic): "M",
}


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 36
  set_speed: int = 112
  personality: int = 72


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)


FONT_SIZES = FontSizes()
COLORS = Colors()
SHADOW_PAD = 3 * SHADOW_SIGMA
_text_shadows: dict[tuple, np.ndarray] = {}


def _text_shadow(font: rl.Font, text: str, size: int, clip: rl.Rectangle) -> np.ndarray:
  """Blurred alpha of the text at 1x, outside the text. Read back from the screen, which is then restored"""
  rl.cpu.target_raylib()
  screen = rl.cpu.screen()
  k = screen.shape[1] // gui_app.width
  text_size = measure_text_cached(font, text, size)
  w, h = min(int(text_size.x) + 1, gui_app.width), min(int(text_size.y) + 1, gui_app.height)
  region = screen[screen.shape[0] - h * k:, :w * k]
  saved = region.copy()
  region[:] = 0
  rl.begin_scissor_mode(0, 0, w, h)
  rl.draw_text_ex(font, text, rl.Vector2(0, 0), size, 0, rl.WHITE)
  rl.cpu.target_raylib()
  rl.begin_scissor_mode(int(clip.x), int(clip.y), int(clip.width), int(clip.height))
  alpha = np.pad(region[::-1, :, 0].reshape(h, k, w, k).mean(axis=(1, 3)) / 255, SHADOW_PAD)
  region[:] = saved

  ys, xs = (np.arange(n) for n in alpha.shape)
  shadow = np.exp(-np.subtract.outer(ys, ys) ** 2 / (2 * SHADOW_SIGMA ** 2)) @ alpha @ np.exp(-np.subtract.outer(xs, xs) ** 2 / (2 * SHADOW_SIGMA ** 2))
  shadow *= (1 - np.roll(alpha, -SHADOW_OFFSET, axis=0)) / (2 * math.pi * SHADOW_SIGMA ** 2)
  return np.ascontiguousarray(np.rint(255 * shadow), dtype=np.uint8)


def _draw_text(font: rl.Font, text: str, pos: rl.Vector2, size: int, alpha: float, clip: rl.Rectangle) -> None:
  key = (font.texture.id, text, size)
  if key not in _text_shadows:
    _text_shadows[key] = _text_shadow(font, text, size, clip)
  shadow = _text_shadows[key]
  h, w = shadow.shape
  rl.cpu.target_raylib()
  rl.cpu.blit(shadow, w, h, w, True, rl.Rectangle(0, 0, w, h), rl.Rectangle(pos.x - SHADOW_PAD, pos.y - SHADOW_PAD + SHADOW_OFFSET, w, h),
              rl.Vector2(0, 0), 0.0, rl.Color(0, 0, 0, int(255 * SHADOW_ALPHA * alpha)), True)
  rl.draw_text_ex(font, text, pos, size, 0, rl.Color(255, 255, 255, int(255 * 0.9 * alpha)))


def _with_alpha(c: rl.Color, alpha: float) -> rl.Color:
  return rl.Color(c.r, c.g, c.b, max(0, min(255, int(round(c.a * alpha)))))


def _camera_type_label(cam_type: int, is_section: bool, rear_passed: bool) -> str:
  if is_section or cam_type == 4:
    return "구간"
  if cam_type == 22:
    return "방지턱"
  if cam_type in REAR_CAMERA_TYPES:
    return "후방통과" if rear_passed else "후방"
  if cam_type in (2, 3):
    return "신호과속"
  if cam_type in (7, 8):
    return "이동식"
  return "과속"


def extract_mici_lane_badge(
  atc_shm: dict | None,
  ev4_shm: dict | None,
) -> tuple[int, int, str, bool, bool, bool]:
  """Resolve (cur_lane, tot_lanes, source, left_yellow, left_blue, right_blue) for comma 4 HUD."""
  lc_d = ev4_shm.get("lane_cam") if isinstance(ev4_shm, dict) and isinstance(ev4_shm.get("lane_cam"), dict) else {}
  ad_d = ev4_shm.get("adasis") if isinstance(ev4_shm, dict) and isinstance(ev4_shm.get("adasis"), dict) else {}
  left_yellow = bool(lc_d.get("left_yellow", False))
  left_blue = bool(lc_d.get("left_blue", False))
  right_blue = bool(lc_d.get("right_blue", False))

  # Priority 1: EV4 OEM 0x1EA live lane index
  if bool(lc_d.get("lane_pos_valid", False)):
    cur = int(lc_d.get("current_lane", 0) or 0)
    tot = int(lc_d.get("lane_count", 0) or 0)
    if 1 <= cur <= tot <= 8:
      return cur, tot, "navi", left_yellow, left_blue, right_blue

  # Priority 2: HybridLaneEstimator authoritative output from ev4_atc_status SHM
  if isinstance(atc_shm, dict):
    cur = int(atc_shm.get("current_lane", 0) or 0)
    tot = int(atc_shm.get("lane_count", 0) or 0)
    src = str(atc_shm.get("lane_est_source") or "")
    conf = float(atc_shm.get("lane_est_conf", 0.0) or 0.0)
    if 1 <= cur <= tot <= 8 and (src == "navi" or conf >= 0.55):
      return cur, tot, (src or "sensor"), left_yellow, left_blue, right_blue

  # Priority 3: ADASIS single-lane confirmation
  if bool(ad_d.get("available", False)) and int(ad_d.get("map_lane_count", 0) or 0) == 1:
    return 1, 1, "edge_map", left_yellow, left_blue, right_blue

  return 0, 0, "none", left_yellow, left_blue, right_blue


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self._set_speed_changed_time: float = 0
    self._personality = ''
    self._show_personality = False
    self.speed: float = 0.0
    self.a_ego: float = 0.0
    self.v_ego_cluster_seen: bool = False
    self._engaged: bool = False
    self._chestnut_fade_time: float = 0

    self._can_draw_top_icons = True
    self._show_wheel_critical = False

    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_display: rl.Font = gui_app.font(FontWeight.DISPLAY)

    self._torque_bar = TorqueBar()

    self._txt_wheel: rl.Texture = gui_app.texture('icons_mici/wheel.png', WHEEL_SIZE, WHEEL_SIZE)
    self._txt_wheel_highlight = glow_highlight_texture('icons_mici/wheel.png', WHEEL_SIZE)
    self._txt_wheel_compact: rl.Texture = gui_app.texture('icons_mici/wheel.png', WHEEL_COMPACT_SIZE, WHEEL_COMPACT_SIZE)
    self._txt_wheel_compact_highlight = glow_highlight_texture('icons_mici/wheel.png', WHEEL_COMPACT_SIZE)

    self._txt_chestnut: rl.Texture = gui_app.texture('icons_mici/chestnut.png', 48, 36)
    self._txt_chestnut_green: rl.Texture = gui_app.texture('icons_mici/chestnut_green.png', 48, 36)
    self._txt_chestnut_orange: rl.Texture = gui_app.texture('icons_mici/chestnut_orange.png', 61, 36)
    self._chestnut_icon: rl.Texture | None = None

    # Custom npilot HUD textures
    self._txt_brake_disc: rl.Texture = gui_app.texture('icons_mici/npilot/brake_disc.png', 22, 22)
    self._txt_tpms: rl.Texture = gui_app.texture('icons_mici/npilot/tire_pressure.png', 13, 28)
    self._txt_speed_bump: rl.Texture = gui_app.texture('icons_mici/npilot/speed_bump.png', 38, 38)
    self._txt_satellite: rl.Texture = gui_app.texture('icons_mici/npilot/satellite.png', 13, 11)

    self._status = StatusFade(0.1)
    self._wheel_critical_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self._wheel_angle_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    self._set_speed_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._set_speed_alpha = 0.0
    self._custom_hud_alpha_filter = FirstOrderFilter(1.0, 0.08, 1 / gui_app.target_fps)
    self._custom_hud_alpha = 1.0
    self._accel_filter = FirstOrderFilter(0.0, 0.15, 1 / gui_app.target_fps)
    self._personality_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._chestnut_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._aux_shm_t: float = 0.0
    self._atc_shm: dict | None = None
    self._cits_shm: dict | None = None
    self._ev4_shm: dict | None = None
    self._atc_mode_cfg: int = 0
    self._overtake_cfg: bool = False

  def set_wheel_critical_icon(self, critical: bool):
    """Set the wheel icon to critical or normal state."""
    self._show_wheel_critical = critical

  def set_torque_bar_hidden(self, hidden: bool):
    self._torque_bar.set_hidden(hidden)

  def set_can_draw_top_icons(self, can_draw_top_icons: bool):
    """Set whether to draw the top part of the HUD."""
    self._can_draw_top_icons = can_draw_top_icons

  def drawing_top_icons(self) -> bool:
    if ui_state.show_custom_hud:
      return bool(self._custom_hud_alpha > 1e-2)
    return bool(self._set_speed_alpha > 1e-2)

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    personality = str(sm['selfdriveState'].personality) if ui_state.received_since_started("selfdriveState") else ''
    if self._personality and personality != self._personality:
      self._set_speed_changed_time = rl.get_time()
      self._show_personality = True
    self._personality = personality
    if not ui_state.received_since_started("carState"):
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      self.a_ego = 0.0
      return

    car_state = sm['carState']

    set_speed = car_state.vCruiseCluster
    engaged = sm['selfdriveState'].enabled
    if (set_speed != self.set_speed and engaged) or (engaged and not self._engaged):
      self._set_speed_changed_time = rl.get_time()
      self._show_personality = False
    if self._engaged and not engaged:
      self._set_speed_changed_time = 0
    if engaged != self._engaged:
      self._chestnut_fade_time = rl.get_time() if engaged else 0
    self._engaged = engaged
    self.set_speed = set_speed
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)
    self.a_ego = float(self._accel_filter.update(car_state.aEgo))

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""
    self._torque_bar.render(rect)

    if ui_state.show_custom_hud:
      self._render_custom_hud(rect)
      return

    if self.is_cruise_set:
      self._draw_set_speed(rect)

    self._draw_model_source(rect)

  def render_steering_wheel(self, rect: rl.Rectangle) -> None:
    """Draw the steering wheel centered at the bottom of rect, after render() has updated state."""
    self._draw_steering_wheel(rect)

  # ---------------------------------------------------------------------------
  # Drawing helpers for Phase 2 Custom HUD (536x240 OLED)
  # ---------------------------------------------------------------------------
  @staticmethod
  def _draw_rounded_box(
    x: float,
    y: float,
    w: float,
    h: float,
    radius: float,
    fill: rl.Color,
    outline: rl.Color | None = None,
    outline_w: float = 1.4,
  ) -> None:
    if w <= 0 or h <= 0:
      return
    r_box = rl.Rectangle(x, y, w, h)
    roundness = min(1.0, max(0.0, radius / max(1.0, min(w, h) * 0.5)))
    if fill.a > 0:
      rl.draw_rectangle_rounded(r_box, roundness, 8, fill)
    if outline is not None and outline.a > 0:
      rl.draw_rectangle_rounded_lines_ex(r_box, roundness, 8, outline_w, outline)

  @staticmethod
  def _draw_text_aligned(
    font: rl.Font,
    text: str,
    x: float,
    y: float,
    font_size: int,
    color: rl.Color,
    align_x: str = "center",
    align_y: str = "middle",
    shadow_alpha: int = 0,
    shadow_offset: float = 1.5,
  ) -> None:
    if not text or color.a <= 0:
      return
    sz = measure_text_cached(font, text, font_size)
    px = x
    if align_x == "center":
      px = x - sz.x * 0.5
    elif align_x == "right":
      px = x - sz.x

    py = y
    if align_y == "middle":
      py = y - sz.y * 0.5
    elif align_y == "bottom":
      py = y - sz.y

    if shadow_alpha > 0:
      rl.draw_text_ex(font, text, rl.Vector2(px + shadow_offset, py + shadow_offset), font_size, 0, rl.Color(0, 0, 0, shadow_alpha))
    rl.draw_text_ex(font, text, rl.Vector2(px, py), font_size, 0, color)

  def _render_custom_hud(self, rect: rl.Rectangle) -> None:
    """Render Zones 1..6 of the comma 4 custom nPilot HUD without colliding with TorqueBar or ConfidenceBall."""
    alpha = float(self._custom_hud_alpha_filter.update(1.0 if self._can_draw_top_icons else 0.0))
    self._custom_hud_alpha = alpha
    if alpha < 1e-2:
      return

    sm = ui_state.sm
    has_car = ui_state.received_since_started("carState")
    car_state = sm["carState"]
    ex_state = car_state.exState
    navi_alive = sm.alive["naviData"] and ui_state.received_since_started("naviData")
    navi = sm["naviData"]

    full_width = rect.width >= 400  # 464px normal camera view vs 275px split-screen navigation view
    left_pad = 8.0 if full_width else 92.0  # avoid left overlay column when split-screen navigation is open

    # =========================================================================
    # ZONE 1: Set Speed (SET) + Applied Speed (적용속도) Box
    # =========================================================================
    conv = 1.0 if ui_state.is_metric else KM_TO_MILE
    raw_cruise_kph = float(ex_state.cruiseMaxSpeed) if ex_state.cruiseMaxSpeed > 0 else float(car_state.vCruiseCluster)
    raw_apply_kph = float(ex_state.applyMaxSpeed) if ex_state.applyMaxSpeed > 0 else raw_cruise_kph
    cruise_on = has_car and (bool(car_state.cruiseState.enabled) or (0 < raw_cruise_kph < SET_SPEED_NA))

    set_disp = round(raw_cruise_kph * conv) if cruise_on and 0 < raw_cruise_kph < SET_SPEED_NA else 0
    apply_disp = round(raw_apply_kph * conv) if cruise_on and 0 < raw_apply_kph < SET_SPEED_NA else set_disp
    is_decel_ctrl = cruise_on and 0 < apply_disp < set_disp

    z1_x = rect.x + left_pad
    z1_y = rect.y + 8.0
    z1_w = 78.0 if full_width else 66.0
    z1_h = 86.0 if full_width else 74.0

    if is_decel_ctrl:
      z1_border = _with_alpha(rl.Color(255, 175, 35, 225), alpha)
    elif cruise_on:
      z1_border = _with_alpha(rl.Color(80, 235, 130, 190), alpha)
    else:
      z1_border = _with_alpha(rl.Color(255, 255, 255, 70), alpha)

    self._draw_rounded_box(z1_x, z1_y, z1_w, z1_h, 12.0, _with_alpha(rl.Color(8, 12, 18, 188), alpha), z1_border, 1.6)

    self._draw_text_aligned(
      self._font_bold, "SET", z1_x + 12.0, z1_y + 14.0, 9,
      _with_alpha(rl.Color(160, 175, 190, 230), alpha), align_x="left"
    )
    set_str = str(set_disp) if set_disp > 0 else CRUISE_DISABLED_CHAR
    set_col = rl.Color(90, 250, 140, 255) if set_disp > 0 else rl.Color(185, 195, 205, 170)
    self._draw_text_aligned(
      self._font_display, set_str, z1_x + z1_w - 10.0, z1_y + 14.0, 14,
      _with_alpha(set_col, alpha), align_x="right"
    )

    div_y = z1_y + 28.0
    rl.draw_line_ex(rl.Vector2(z1_x + 8.0, div_y), rl.Vector2(z1_x + z1_w - 8.0, div_y), 1.0, _with_alpha(rl.Color(255, 255, 255, 48), alpha))

    apply_lbl = "적용 ▼" if is_decel_ctrl else "적용속도"
    apply_lbl_col = rl.Color(255, 195, 65, 250) if is_decel_ctrl else rl.Color(175, 190, 205, 215)
    self._draw_text_aligned(self._font_bold, apply_lbl, z1_x + z1_w * 0.5, z1_y + 39.0, 9, _with_alpha(apply_lbl_col, alpha))

    apply_str = str(apply_disp) if apply_disp > 0 else CRUISE_DISABLED_CHAR
    apply_num_col = rl.Color(255, 185, 35, 255) if is_decel_ctrl else (rl.Color(255, 255, 255, 250) if apply_disp > 0 else rl.Color(185, 195, 205, 160))
    self._draw_text_aligned(
      self._font_display, apply_str, z1_x + z1_w * 0.5, z1_y + (64.0 if full_width else 58.0), 22 if full_width else 19,
      _with_alpha(apply_num_col, alpha), shadow_alpha=int(120 * alpha), shadow_offset=1.2
    )

    # =========================================================================
    # ZONE 2: Speed Camera / Section Camera + Distance (or Road Speed Limit)
    # =========================================================================
    active_nda = int(navi.active) if navi_alive else 0
    cam_limit = int(navi.camLimitSpeed) if navi_alive else 0
    cam_dist = int(navi.camLimitSpeedLeftDist) if navi_alive else 0
    sec_limit = int(navi.sectionLimitSpeed) if navi_alive else 0
    sec_dist = int(navi.sectionLeftDist) if navi_alive else 0
    road_limit = int(navi.roadLimitSpeed) if navi_alive else 0
    cam_type = int(navi.camType) if navi_alive else 0
    rear_passed = bool(navi.camRearPassed) if navi_alive else False

    if road_limit <= 0 and active_nda in (0, 3) and has_car and ex_state.navSpeedLimit > 0:
      road_limit = int(ex_state.navSpeedLimit)

    active_limit = 0
    left_dist = 0
    now_sec_m = time.monotonic()
    if (now_sec_m - getattr(self, "_sec_shm_t", 0.0)) >= 0.4:
      self._sec_shm_t = now_sec_m
      try:
        _ns = read_navi_nda_status_shm(max_age_s=2.5)
        self._sec_avg_st = _ns.get("section_avg") if isinstance(_ns, dict) else None
      except Exception:
        self._sec_avg_st = None
    _sa = getattr(self, "_sec_avg_st", None)

    is_section = False
    if cam_limit > 0 and cam_dist > 0:
      active_limit = cam_limit
      left_dist = cam_dist
    elif cam_type == 22 and cam_dist > 0:
      active_limit = 30
      left_dist = cam_dist
    elif sec_limit > 0 and sec_dist > 0:
      active_limit = sec_limit
      left_dist = sec_dist
      is_section = True
    elif isinstance(_sa, dict) and _sa.get("active") and _sa.get("limit_kph"):
      # Keep section speed sign + sub-pill visible across 600s tunnel bridge / car-only 0x363 zones
      active_limit = int(_sa["limit_kph"])
      left_dist = int(round(_sa.get("remaining_m") or 0))
      is_section = True

    sign_cx = z1_x + z1_w + (38.0 if full_width else 30.0)
    sign_cy = rect.y + 40.0

    if active_limit > 0:
      sign_r = 26.0 if full_width else 22.0
      if cam_type == 22 and not is_section:
        # Speed bump icon
        self._draw_rounded_box(sign_cx - sign_r, sign_cy - sign_r, sign_r * 2, sign_r * 2, 12.0, _with_alpha(rl.Color(20, 22, 28, 210), alpha), _with_alpha(rl.Color(255, 200, 50, 220), alpha), 1.5)
        rl.draw_texture_ex(
          self._txt_speed_bump,
          rl.Vector2(sign_cx - self._txt_speed_bump.width * 0.5, sign_cy - self._txt_speed_bump.height * 0.5),
          0.0, 1.0, _with_alpha(rl.WHITE, alpha)
        )
      else:
        # Korean Red Circle Speed Limit Sign
        rl.draw_circle(int(round(sign_cx)), int(round(sign_cy + 1.5)), sign_r + 1.0, _with_alpha(rl.Color(0, 0, 0, 145), alpha))
        rl.draw_circle(int(round(sign_cx)), int(round(sign_cy)), sign_r, _with_alpha(rl.Color(232, 32, 38, 255), alpha))
        rl.draw_circle(int(round(sign_cx)), int(round(sign_cy)), sign_r - 6.0, _with_alpha(rl.Color(252, 252, 252, 255), alpha))
        lim_font = 18 if active_limit < 100 else 15
        self._draw_text_aligned(self._font_display, str(active_limit), sign_cx, sign_cy + 0.5, lim_font, _with_alpha(rl.Color(18, 18, 22, 255), alpha))

      # Top camera type mini tag
      type_lbl = _camera_type_label(cam_type, is_section, rear_passed)
      tag_w = 46.0 if len(type_lbl) >= 4 else 36.0
      self._draw_rounded_box(
        sign_cx - tag_w * 0.5, rect.y + 5.0, tag_w, 15.0, 6.0,
        _with_alpha(rl.Color(220, 28, 35, 245), alpha), _with_alpha(rl.Color(255, 255, 255, 210), alpha), 1.0
      )
      self._draw_text_aligned(self._font_bold, type_lbl, sign_cx, rect.y + 12.5, 8, _with_alpha(rl.WHITE, alpha))

      # Bottom remaining distance pill (+ fused section average / target / cannotMeet sub-pill)
      if left_dist > 0:
        dist_str = f"{left_dist}m" if left_dist < 1000 else f"{left_dist / 1000.0:.1f}km"
        self._draw_rounded_box(
          sign_cx - 28.0, rect.y + 70.0, 56.0, 22.0, 8.0,
          _with_alpha(rl.Color(25, 10, 12, 220), alpha), _with_alpha(rl.Color(255, 110, 90, 225), alpha), 1.3
        )
        self._draw_text_aligned(self._font_display, dist_str, sign_cx, rect.y + 81.0, 11, _with_alpha(rl.Color(255, 215, 90, 255), alpha))
      if is_section:
        try:
          if isinstance(_sa, dict) and _sa.get("active"):
            avg_v = _sa.get("average_kph")
            tgt_v = _sa.get("target_kph")
            if bool(_sa.get("cannot_meet", False)):
              sub_txt = f"초과불가 {int(tgt_v)}" if tgt_v is not None else "초과불가"
              sub_col = rl.Color(255, 95, 95, 255)
            elif avg_v is not None and tgt_v is not None:
              sub_txt = f"{int(round(float(avg_v)))}·목{int(tgt_v)}"
              sub_col = rl.Color(255, 215, 120, 255) if float(avg_v) > float(active_limit) else rl.Color(150, 240, 255, 255)
            elif avg_v is not None:
              sub_txt = f"평균 {int(round(float(avg_v)))}"
              sub_col = rl.Color(255, 215, 120, 255) if float(avg_v) > float(active_limit) else rl.Color(150, 240, 255, 255)
            else:
              sub_txt = ""
              sub_col = rl.WHITE
            if sub_txt:
              self._draw_rounded_box(
                sign_cx - 32.0, rect.y + 94.0, 64.0, 17.0, 6.0,
                _with_alpha(rl.Color(12, 16, 24, 215), alpha), _with_alpha(sub_col, alpha * 0.8), 1.0
              )
              self._draw_text_aligned(self._font_bold, sub_txt, sign_cx, rect.y + 102.5, 8, _with_alpha(sub_col, alpha))
        except Exception:
          pass
    elif 0 < road_limit < 200 and full_width:
      r_small = 22.0
      sc_y = rect.y + 36.0
      rl.draw_circle(int(round(sign_cx)), int(round(sc_y)), r_small, _with_alpha(rl.Color(215, 42, 46, 225), alpha))
      rl.draw_circle(int(round(sign_cx)), int(round(sc_y)), r_small - 5.0, _with_alpha(rl.Color(248, 248, 250, 238), alpha))
      lim_font = 14 if road_limit < 100 else 12
      self._draw_text_aligned(self._font_display, str(road_limit), sign_cx, sc_y + 0.5, lim_font, _with_alpha(rl.Color(20, 20, 25, 245), alpha))
      self._draw_text_aligned(
        self._font_bold, "순정제한" if active_nda == 3 else "도로제한", sign_cx, sc_y + 30.0, 8,
        _with_alpha(rl.Color(220, 230, 240, 200), alpha), shadow_alpha=int(120 * alpha), shadow_offset=1.0
      )

    # =========================================================================
    # ZONE 3: Current Vehicle Speed + Gear Shifter Badge (Sky Center-Top)
    # =========================================================================
    spd_cx = (rect.x + 232.0) if full_width else (rect.x + rect.width - 42.0)
    spd_cy = rect.y + 39.0
    spd_font = 46 if full_width else 36

    if self.a_ego > 0.12:
      t = min(1.0, (self.a_ego - 0.12) / 1.6)
      spd_col = rl.Color(int(round(255 - 125 * t)), int(round(255 - 25 * t)), 255, 255)
    elif self.a_ego < -0.12:
      t = min(1.0, (-self.a_ego - 0.12) / 2.2)
      spd_col = rl.Color(255, int(round(255 - 140 * t)), int(round(255 - 145 * t)), 255)
    else:
      spd_col = rl.Color(255, 255, 255, 255)

    cur_spd_str = str(round(self.speed))
    self._draw_text_aligned(
      self._font_display, cur_spd_str, spd_cx, spd_cy, spd_font,
      _with_alpha(spd_col, alpha), shadow_alpha=int(180 * alpha), shadow_offset=2.0
    )

    if full_width:
      gear_str = GEAR_LABELS.get(int(getattr(car_state.gearShifter, "raw", car_state.gearShifter)), "D") if has_car else "P"
      gx = spd_cx + (50.0 if len(cur_spd_str) >= 3 else 42.0)
      self._draw_rounded_box(
        gx - 11.0, rect.y + 16.0, 22.0, 22.0, 6.0,
        _with_alpha(rl.Color(0, 0, 0, 168), alpha), _with_alpha(rl.Color(120, 245, 160, 180), alpha), 1.2
      )
      self._draw_text_aligned(self._font_display, gear_str, gx, rect.y + 27.0, 11, _with_alpha(rl.Color(110, 255, 155, 255), alpha))
      unit_str = "km/h" if ui_state.is_metric else "mph"
      self._draw_text_aligned(
        self._font_semi_bold, unit_str, gx, rect.y + 50.0, 9,
        _with_alpha(rl.Color(220, 230, 240, 205), alpha), shadow_alpha=int(130 * alpha), shadow_offset=1.0
      )

    if not full_width:
      # When split-screen navigation panel occupies 261px on the right, keep right/bottom auxiliary zones hidden
      return

    # =========================================================================
    # ZONE 4: Top-Right Status Badges (NDA/HDA/순정 + E2E/LL + Traffic Light / GPS)
    # Kept strictly <= x=486 so ConfidenceBall (x=494..526) never collides!
    # =========================================================================
    z4_x = rect.x + 312.0  # 384px on 536x240
    if active_nda == 1:
      nda_str = "NDA2" if navi.isNda2 else "NDA"
      nda_bg, nda_bd, nda_fg = rl.Color(12, 42, 32, 215), rl.Color(70, 235, 145, 215), rl.Color(95, 255, 165, 255)
    elif active_nda == 2:
      nda_str = "HDA2" if navi.isNda2 else "HDA"
      nda_bg, nda_bd, nda_fg = rl.Color(12, 42, 32, 215), rl.Color(70, 235, 145, 215), rl.Color(95, 255, 165, 255)
    elif active_nda == 3:
      nda_str = "순정"
      nda_bg, nda_bd, nda_fg = rl.Color(12, 34, 56, 215), rl.Color(56, 189, 248, 220), rl.Color(125, 225, 255, 255)
    else:
      nda_str = "OP"
      nda_bg, nda_bd, nda_fg = rl.Color(18, 22, 30, 185), rl.Color(255, 255, 255, 70), rl.Color(200, 212, 225, 215)

    self._draw_rounded_box(z4_x, rect.y + 10.0, 50.0, 22.0, 7.0, _with_alpha(nda_bg, alpha), _with_alpha(nda_bd, alpha), 1.2)
    self._draw_text_aligned(self._font_display, nda_str, z4_x + 25.0, rect.y + 21.0, 10, _with_alpha(nda_fg, alpha))

    is_ll = ui_state.use_lanelines
    lm_str = "LL" if is_ll else "E2E"
    lm_bg = rl.Color(14, 36, 58, 215) if is_ll else rl.Color(38, 20, 62, 215)
    lm_bd = rl.Color(85, 205, 255, 220) if is_ll else rl.Color(185, 125, 255, 220)
    lm_fg = rl.Color(125, 225, 255, 255) if is_ll else rl.Color(215, 175, 255, 255)
    self._draw_rounded_box(z4_x + 54.0, rect.y + 10.0, 48.0, 22.0, 7.0, _with_alpha(lm_bg, alpha), _with_alpha(lm_bd, alpha), 1.2)
    self._draw_text_aligned(self._font_display, lm_str, z4_x + 78.0, rect.y + 21.0, 10, _with_alpha(lm_fg, alpha))

    # Row 2: Live Traffic Signal (if available) OR GPS Accuracy pill
    drew_ts = False
    if navi_alive and navi.ts.distance > 0:
      ts = navi.ts
      if ts.isRedLightOn or ts.isLeftLightOn or ts.isGreenLightOn:
        drew_ts = True
        self._draw_rounded_box(
          z4_x, rect.y + 37.0, 102.0, 26.0, 9.0,
          _with_alpha(rl.Color(10, 14, 20, 218), alpha), _with_alpha(rl.Color(255, 255, 255, 70), alpha), 1.0
        )
        lamp_y = int(round(rect.y + 50.0))
        red_col = rl.Color(252, 55, 58, 255) if ts.isRedLightOn else rl.Color(95, 35, 35, 170)
        left_col = rl.Color(40, 232, 95, 255) if ts.isLeftLightOn else rl.Color(35, 78, 45, 170)
        grn_col = rl.Color(40, 232, 95, 255) if ts.isGreenLightOn else rl.Color(35, 78, 45, 170)
        rl.draw_circle(int(round(z4_x + 11.0)), lamp_y, 5.2, _with_alpha(red_col, alpha))
        rl.draw_circle(int(round(z4_x + 27.0)), lamp_y, 5.2, _with_alpha(left_col, alpha))
        rl.draw_circle(int(round(z4_x + 43.0)), lamp_y, 5.2, _with_alpha(grn_col, alpha))

        remain_s = max(int(ts.greenLightRemainTime), int(ts.leftLightRemainTime), int(ts.redLightRemainTime))
        if remain_s > 0:
          ts_txt = f"{remain_s}s"
          ts_fg = rl.Color(255, 105, 105, 255) if (ts.isRedLightOn and not ts.isGreenLightOn and not ts.isLeftLightOn) else rl.Color(95, 255, 140, 255)
        else:
          ts_txt = f"{int(ts.distance)}m"
          ts_fg = rl.Color(225, 235, 245, 240)
        self._draw_text_aligned(self._font_display, ts_txt, z4_x + 76.0, rect.y + 50.0, 11, _with_alpha(ts_fg, alpha))

    if not drew_ts and sm.alive["gpsLocationExternal"] and ui_state.received_since_started("gpsLocationExternal"):
      gps_acc = float(sm["gpsLocationExternal"].horizontalAccuracy)
      if 0.01 <= gps_acc <= 25.0:
        gx_pill = z4_x + 20.0
        self._draw_rounded_box(
          gx_pill, rect.y + 37.0, 82.0, 22.0, 8.0,
          _with_alpha(rl.Color(10, 14, 20, 185), alpha), _with_alpha(rl.Color(255, 255, 255, 55), alpha), 1.0
        )
        rl.draw_texture_ex(self._txt_satellite, rl.Vector2(gx_pill + 7.0, rect.y + 42.5), 0.0, 1.0, _with_alpha(rl.Color(255, 255, 255, 230), alpha))
        self._draw_text_aligned(self._font_bold, f"GPS {gps_acc:.1f}m", gx_pill + 49.0, rect.y + 48.0, 9, _with_alpha(rl.Color(210, 230, 245, 235), alpha))

    # Row 3: Live Cut-in / ATC / Auto Overtake / C-ITS Stop Mini Badge (y=66..86, strictly x<=486)
    now_m = time.monotonic()
    if now_m - self._aux_shm_t >= 0.10:
      self._aux_shm_t = now_m
      try:
        self._ev4_shm = read_ev4_adas_navi_shm(max_age_s=1.2)
      except Exception:
        self._ev4_shm = None
      try:
        self._atc_shm = read_ev4_atc_status_shm()
      except Exception:
        self._atc_shm = None
      try:
        self._cits_shm = read_cits_stop_status_shm()
      except Exception:
        self._cits_shm = None
      try:
        self._atc_mode_cfg = int(round(float(ntune_common_get("atcMode"))))
        self._overtake_cfg = float(ntune_common_get("autoOvertakeEnabled")) >= 0.5
      except Exception:
        pass

    pill_txt = ""
    pill_bg = rl.Color(12, 18, 28, 195)
    pill_bd = rl.Color(255, 255, 255, 70)
    pill_fg = rl.Color(205, 220, 235, 235)
    cits_s = self._cits_shm if isinstance(self._cits_shm, dict) else None
    atc_s = self._atc_shm if isinstance(self._atc_shm, dict) else None
    mr_s = self._ev4_shm.get("multi_radar") if isinstance(self._ev4_shm, dict) else None
    ci_s = mr_s.get("cutin") if isinstance(mr_s, dict) else None

    if isinstance(ci_s, dict) and bool(ci_s.get("active")):
      ci_side = str(ci_s.get("side") or "")
      ci_d = int(round(float(ci_s.get("dist_m") or 0.0)))
      ci_urg = (ci_d <= 12) or (str(ci_s.get("stage") or "") == "entering")
      if ci_side == "left":
        pill_txt = f"◀ 끼어들기 {ci_d}m" if ci_d > 0 else "◀ 좌측 끼어들기"
      elif ci_side == "right":
        pill_txt = f"끼어들기 {ci_d}m ▶" if ci_d > 0 else "우측 끼어들기 ▶"
      else:
        pill_txt = f"끼어들기 {ci_d}m" if ci_d > 0 else "끼어들기 주의"
      if ci_urg:
        pill_bg, pill_bd, pill_fg = rl.Color(120, 18, 24, 245), rl.Color(255, 85, 85, 255), rl.Color(255, 235, 235, 255)
      else:
        pill_bg, pill_bd, pill_fg = rl.Color(102, 46, 10, 240), rl.Color(251, 191, 36, 250), rl.Color(254, 243, 199, 255)
    elif cits_s and bool(cits_s.get("active")):
      c_st = str(cits_s.get("state") or "")
      c_dist = int(round(float(cits_s.get("dist_m") or 0.0)))
      if c_st == "stop":
        pill_txt = "신호 정지" if c_dist <= 4 else f"적신호 {c_dist}m"
        pill_bg, pill_bd, pill_fg = rl.Color(85, 16, 20, 235), rl.Color(255, 85, 85, 245), rl.Color(255, 225, 225, 255)
      elif c_st == "pre_red":
        pill_txt = f"곧 적신호 {c_dist}m" if c_dist > 0 else "곧 적신호"
        pill_bg, pill_bd, pill_fg = rl.Color(74, 42, 10, 230), rl.Color(251, 191, 36, 240), rl.Color(254, 240, 138, 255)
    elif atc_s and (bool(atc_s.get("manual_return_alert")) or str(atc_s.get("overtake_stage") or "") == "manual_return"):
      pill_txt = "우측 직접 복귀"
      pill_bg, pill_bd, pill_fg = rl.Color(110, 44, 8, 240), rl.Color(251, 146, 60, 250), rl.Color(255, 237, 213, 255)
    elif atc_s and str(atc_s.get("overtake_stage") or "") == "returning_backoff":
      rc = int(atc_s.get("return_retry_count") or 1)
      rm = int(atc_s.get("return_retry_max") or 2)
      pill_txt = f"복귀재시도 {rc}/{rm}"
      pill_bg, pill_bd, pill_fg = rl.Color(74, 42, 10, 235), rl.Color(251, 191, 36, 240), rl.Color(254, 240, 138, 255)
    elif atc_s and str(atc_s.get("gap_seek_mode") or "none") in ("yield", "advance"):
      pill_txt = "갭 정렬 감속" if atc_s.get("gap_seek_mode") == "yield" else "갭 정렬 가속"
      pill_bg, pill_bd, pill_fg = rl.Color(12, 48, 72, 235), rl.Color(56, 189, 248, 240), rl.Color(186, 230, 253, 255)
    elif atc_s and str(atc_s.get("overtake_stage") or "none") == "passing":
      ot_boost = float(atc_s.get("overtake_boost_kph") or 0.0)
      hb = str(atc_s.get("hud_badge") or "")
      if "연속" in hb:
        pill_txt = "연속 추월"
      else:
        pill_txt = f"추월 +{int(round(ot_boost))}" if ot_boost >= 1.0 else "추월 통과중"
      pill_bg, pill_bd, pill_fg = rl.Color(10, 50, 68, 235), rl.Color(56, 189, 248, 245), rl.Color(186, 230, 253, 255)
    elif atc_s and str(atc_s.get("odd_degraded_reason") or "") and not bool(atc_s.get("active")):
      odd_r = str(atc_s.get("odd_degraded_reason") or "")
      pill_txt = odd_r[:8]
      pill_bg, pill_bd, pill_fg = rl.Color(92, 34, 12, 235), rl.Color(251, 146, 60, 240), rl.Color(255, 228, 196, 255)
    elif atc_s and str(atc_s.get("queued_dir") or "none") in ("left", "right"):
      q_arrow = "←" if atc_s.get("queued_dir") == "left" else "→"
      pill_txt = f"연속변경 {q_arrow}"
      pill_bg, pill_bd, pill_fg = rl.Color(12, 54, 42, 235), rl.Color(52, 211, 153, 240), rl.Color(167, 243, 208, 255)
    elif atc_s and str(atc_s.get("manual_blocked_reason") or ""):
      mblk = str(atc_s.get("manual_blocked_reason") or "")
      if "동시변경" in mblk:
        pill_txt = "동시변경 차단"
      elif "버스" in mblk:
        pill_txt = "버스전용 대기"
      elif "중앙선" in mblk:
        pill_txt = "중앙선 대기"
      elif "실선" in mblk:
        pill_txt = "실선 대기"
      elif "측방" in mblk:
        pill_txt = "전측방 대기"
      elif "고속접근" in mblk:
        pill_txt = "후측방 고속"
      elif "후측방" in mblk or "후방접근" in mblk:
        pill_txt = "후측방 대기"
      elif "터널" in mblk:
        pill_txt = "터널 대기"
      elif "교차로" in mblk:
        pill_txt = "교차로 대기"
      else:
        pill_txt = mblk[:8]
      pill_bg, pill_bd, pill_fg = rl.Color(74, 42, 10, 235), rl.Color(251, 191, 36, 240), rl.Color(254, 240, 138, 255)
    elif atc_s and bool(atc_s.get("active")):
      act = str(atc_s.get("action") or "")
      phase = str(atc_s.get("phase") or "")
      blk_r = str(atc_s.get("blocked_reason") or "")
      if act == "overtake_left":
        if phase in ("blocked", "waiting"):
          pill_txt = "동시변경" if "동시변경" in blk_r else ("버스전용" if "버스" in blk_r else ("실선 대기" if "실선" in blk_r else "추월 대기"))
          pill_bg, pill_bd, pill_fg = rl.Color(74, 42, 10, 235), rl.Color(251, 191, 36, 240), rl.Color(254, 240, 138, 255)
        else:
          pill_txt = "통과 진입←" if bool(atc_s.get("pass_through_active")) else "자동추월 ←"
          pill_bg, pill_bd, pill_fg = rl.Color(10, 50, 68, 235), rl.Color(56, 189, 248, 240), rl.Color(186, 230, 253, 255)
      elif act == "overtake_return_right":
        pill_txt = "복귀 대기" if phase in ("blocked", "waiting") else ("통과 진입→" if bool(atc_s.get("pass_through_active")) else "우측복귀 →")
        pill_bg, pill_bd, pill_fg = rl.Color(12, 54, 42, 235), rl.Color(52, 211, 153, 240), rl.Color(167, 243, 208, 255)
      elif act == "keep_right_return":
        pill_txt = "1차로 양보→"
        pill_bg, pill_bd, pill_fg = rl.Color(12, 54, 42, 235), rl.Color(52, 211, 153, 240), rl.Color(167, 243, 208, 255)
      elif act == "merge_yield_left":
        pill_txt = "합류 양보←"
        pill_bg, pill_bd, pill_fg = rl.Color(10, 50, 68, 235), rl.Color(56, 189, 248, 240), rl.Color(186, 230, 253, 255)
      elif act in ("pre_lane_left", "fork_left", "turn_left", "uturn"):
        pill_txt = "ATC 대기←" if phase in ("blocked", "waiting") else ("유턴 감속" if act == "uturn" else "ATC ←")
        pill_bg, pill_bd, pill_fg = rl.Color(14, 52, 40, 230), rl.Color(74, 222, 128, 235), rl.Color(187, 247, 208, 255)
      elif act in ("pre_lane_right", "fork_right", "turn_right"):
        pill_txt = "ATC 대기→" if phase in ("blocked", "waiting") else "ATC →"
        pill_bg, pill_bd, pill_fg = rl.Color(14, 52, 40, 230), rl.Color(74, 222, 128, 235), rl.Color(187, 247, 208, 255)
      elif act == "roundabout":
        pill_txt = "회전교차로"
        pill_bg, pill_bd, pill_fg = rl.Color(68, 44, 12, 230), rl.Color(251, 191, 36, 235), rl.Color(254, 240, 138, 255)
    else:
      if self._atc_mode_cfg >= 2 and self._overtake_cfg:
        pill_txt = "ATC · 추월"
        pill_bg, pill_bd, pill_fg = rl.Color(12, 34, 46, 180), rl.Color(56, 189, 248, 130), rl.Color(165, 225, 255, 215)
      elif self._overtake_cfg:
        pill_txt = "자동추월 ON"
        pill_bg, pill_bd, pill_fg = rl.Color(12, 34, 46, 180), rl.Color(56, 189, 248, 130), rl.Color(165, 225, 255, 215)
      elif self._atc_mode_cfg >= 2:
        pill_txt = "ATC 전체" if self._atc_mode_cfg >= 3 else "ATC IC"
        pill_bg, pill_bd, pill_fg = rl.Color(12, 38, 28, 175), rl.Color(74, 222, 128, 120), rl.Color(165, 245, 200, 210)

    if pill_txt:
      self._draw_rounded_box(
        z4_x, rect.y + 66.0, 102.0, 20.0, 7.0,
        _with_alpha(pill_bg, alpha), _with_alpha(pill_bd, alpha), 1.1
      )
      self._draw_text_aligned(self._font_bold, pill_txt, z4_x + 51.0, rect.y + 76.0, 9, _with_alpha(pill_fg, alpha))

    # =========================================================================
    # ZONE 3B: Compact Visual Multi-Lane Position Pill (right below Hero Speed)
    # Centered at spd_cx (rect.x + 232), y = 66..86 -> ZERO collision with Zones 1..6!
    # =========================================================================
    lp_cur, lp_tot, lp_src, lp_ly, lp_lb, lp_rb = extract_mici_lane_badge(atc_s, self._ev4_shm)
    if 1 <= lp_cur <= lp_tot <= 8:
      is_confirmed = lp_src in ("navi", "edge_map")
      lp_txt = f"{lp_cur}/{lp_tot}차로" if is_confirmed else f"~{lp_cur}/{lp_tot}차로"
      lp_bg = rl.Color(10, 22, 34, 212) if is_confirmed else rl.Color(12, 20, 32, 198)
      lp_bd = rl.Color(56, 224, 248, 225) if lp_src == "navi" else (
        rl.Color(74, 222, 128, 210) if lp_src == "edge_map" else rl.Color(125, 195, 255, 185)
      )
      lp_fg = rl.Color(186, 244, 255, 255) if is_confirmed else rl.Color(195, 225, 250, 240)
      n_bars = min(lp_tot, 6)
      cur_bar = max(1, min(n_bars, lp_cur))
      bar_w = 5.0 if n_bars <= 4 else 4.0
      bar_gap = 2.0
      bars_total_w = n_bars * bar_w + max(0, n_bars - 1) * bar_gap
      txt_sz = measure_text_cached(self._font_bold, lp_txt, 9)
      pill_w = min(114.0, max(78.0, 10.0 + bars_total_w + 7.0 + txt_sz.x + 8.0))
      px_lp = spd_cx - pill_w * 0.5
      py_lp = rect.y + 66.0
      self._draw_rounded_box(px_lp, py_lp, pill_w, 20.0, 7.0, _with_alpha(lp_bg, alpha), _with_alpha(lp_bd, alpha), 1.1)
      bx_start = px_lp + 7.0
      if lp_ly:
        rl.draw_line_ex(
          rl.Vector2(bx_start - 2.5, py_lp + 4.5), rl.Vector2(bx_start - 2.5, py_lp + 15.5),
          1.4, _with_alpha(rl.Color(250, 204, 21, 245), alpha)
        )
      for bi in range(1, n_bars + 1):
        bx_i = bx_start + (bi - 1) * (bar_w + bar_gap)
        is_ego_b = (bi == cur_bar)
        is_bus_b = (lp_lb and bi == cur_bar - 1) or (lp_rb and bi == cur_bar + 1)
        if is_ego_b:
          b_col = rl.Color(56, 238, 255, 255) if lp_src == "navi" else rl.Color(74, 232, 165, 255)
          self._draw_rounded_box(bx_i, py_lp + 4.0, bar_w, 12.0, 2.0, _with_alpha(b_col, alpha))
        elif is_bus_b:
          self._draw_rounded_box(bx_i, py_lp + 5.0, bar_w, 10.0, 2.0, _with_alpha(rl.Color(59, 130, 246, 240), alpha))
        else:
          self._draw_rounded_box(bx_i, py_lp + 5.5, bar_w, 9.0, 1.8, _with_alpha(rl.Color(120, 145, 175, 135), alpha))
      tx_lp = bx_start + bars_total_w + 6.0
      self._draw_text_aligned(self._font_bold, lp_txt, tx_lp, py_lp + 10.0, 9, _with_alpha(lp_fg, alpha), align_x="left")

    # =========================================================================
    # ZONE 5: Bottom-Left Status — Brake Light + AUTO HOLD (x=80..163, y=196..230)
    # Sits cleanly left of TorqueBar (x=172..434)
    # =========================================================================
    z5_x = rect.x + 8.0
    z5_y = rect.y + rect.height - 44.0
    brake_on = has_car and bool(ex_state.brakeLights or car_state.brakePressed)
    brk_bg = rl.Color(75, 16, 20, 225) if brake_on else rl.Color(12, 16, 22, 160)
    brk_bd = rl.Color(255, 80, 80, 235) if brake_on else rl.Color(255, 255, 255, 45)
    self._draw_rounded_box(z5_x, z5_y, 36.0, 34.0, 10.0, _with_alpha(brk_bg, alpha), _with_alpha(brk_bd, alpha), 1.3)
    brk_ic_alpha = (1.0 if brake_on else 0.35) * alpha
    rl.draw_texture_ex(
      self._txt_brake_disc,
      rl.Vector2(z5_x + 18.0 - self._txt_brake_disc.width * 0.5, z5_y + 17.0 - self._txt_brake_disc.height * 0.5),
      0.0, 1.0, rl.Color(255, 255, 255, max(0, min(255, int(round(255 * brk_ic_alpha)))))
    )

    autohold_state = int(ex_state.autoHold) if has_car else 0
    if has_car and car_state.brakeHoldActive and autohold_state == 0:
      autohold_state = 1
    if autohold_state > 1:
      ah_bg, ah_bd, ah_fg = rl.Color(68, 44, 12, 225), rl.Color(255, 185, 50, 230), rl.Color(255, 205, 85, 250)
    elif autohold_state == 1:
      ah_bg, ah_bd, ah_fg = rl.Color(14, 52, 32, 220), rl.Color(75, 240, 135, 225), rl.Color(95, 255, 150, 250)
    else:
      ah_bg, ah_bd, ah_fg = rl.Color(12, 16, 22, 160), rl.Color(255, 255, 255, 45), rl.Color(180, 190, 200, 115)

    ah_x = z5_x + 41.0
    self._draw_rounded_box(ah_x, z5_y, 42.0, 34.0, 10.0, _with_alpha(ah_bg, alpha), _with_alpha(ah_bd, alpha), 1.3)
    self._draw_text_aligned(self._font_display, "AUTO", ah_x + 21.0, z5_y + 11.0, 7, _with_alpha(ah_fg, alpha))
    self._draw_text_aligned(self._font_display, "HOLD", ah_x + 21.0, z5_y + 23.0, 7, _with_alpha(ah_fg, alpha))

    # =========================================================================
    # ZONE 6: Bottom-Right Mini 4-Wheel TPMS (x=435..488, y=180..232)
    # Sits between TorqueBar (x<=434) and ConfidenceBall (x>=494)
    # =========================================================================
    tpms = ex_state.tpms
    tp_vals = (float(tpms.fl), float(tpms.fr), float(tpms.rl), float(tpms.rr)) if has_car else (0.0, 0.0, 0.0, 0.0)
    if has_car and (tpms.enabled or any(5.0 <= v <= 65.0 for v in tp_vals)):
      z6_x = rect.x + 363.0  # 435px
      z6_y = rect.y + rect.height - 60.0  # 180px
      self._draw_rounded_box(
        z6_x, z6_y, 53.0, 52.0, 10.0,
        _with_alpha(rl.Color(10, 14, 20, 188), alpha), _with_alpha(rl.Color(255, 255, 255, 55), alpha), 1.0
      )
      rl.draw_texture_ex(
        self._txt_tpms,
        rl.Vector2(z6_x + 26.5 - self._txt_tpms.width * 0.5, z6_y + 26.0 - self._txt_tpms.height * 0.5),
        0.0, 1.0, rl.Color(255, 255, 255, int(round(190 * alpha)))
      )
      coords = (
        (z6_x + 11.0, z6_y + 15.0, tp_vals[0]),
        (z6_x + 42.0, z6_y + 15.0, tp_vals[1]),
        (z6_x + 11.0, z6_y + 38.0, tp_vals[2]),
        (z6_x + 42.0, z6_y + 38.0, tp_vals[3]),
      )
      for tx, ty, val in coords:
        if 5.0 <= val <= 65.0:
          v_str = str(round(val))
          v_col = rl.Color(255, 95, 95, 255) if val < 31.0 else rl.Color(235, 245, 255, 240)
        else:
          v_str = "--"
          v_col = rl.Color(170, 180, 190, 140)
        self._draw_text_aligned(self._font_bold, v_str, tx, ty, 9, _with_alpha(v_col, alpha))

    # Keep chestnut indicator functional if connected
    self._draw_model_source(rect)

  def _draw_model_source(self, rect: rl.Rectangle) -> None:
    loading = ui_state.chestnut_state == ChestnutState.LOADING
    if loading:
      icon = self._txt_chestnut
      opacity = 0.35 + 0.65 * (0.5 - 0.5 * math.cos(rl.get_time() * 6.0))
    elif ui_state.chestnut_state in (ChestnutState.UNCOMPILED, ChestnutState.FAILED):
      icon = self._txt_chestnut_orange
      opacity = 1.0
    elif ui_state.chestnut_state == ChestnutState.ACTIVE:
      icon = self._txt_chestnut_green
      opacity = 1.0
    else:
      return

    if icon is not self._chestnut_icon:
      self._chestnut_fade_time = rl.get_time()
      self._chestnut_icon = icon
    visible = loading or rl.get_time() - self._chestnut_fade_time < SET_SPEED_PERSISTENCE
    alpha = self._chestnut_alpha_filter.update(visible)
    if alpha < 1e-2:
      return

    y_off = 50 if ui_state.show_custom_hud else 10
    pos = rl.Vector2(rect.x + 14, rect.y + rect.height - y_off - icon.height)
    rl.draw_texture_ex(icon, pos, 0.0, 1.0, rl.Color(255, 255, 255, int(255 * opacity * alpha)))

  def _draw_steering_wheel(self, rect: rl.Rectangle) -> None:
    engaged = self._status.weight(UIStatus.ENGAGED)
    critical = self._wheel_critical_filter.update(self._show_wheel_critical) * engaged
    status_color = self._status.color({UIStatus.ENGAGED: WHEEL_GREEN, UIStatus.OVERRIDE: WHEEL_WHITE, UIStatus.DISENGAGED: WHEEL_WHITE})
    wheel_color = lerp_color(status_color, WHEEL_ORANGE, critical)

    compact_mode = ui_state.show_custom_hud and abs(rect.width - SIDE_PANEL_WIDTH) < 2.0
    wheel_txt = self._txt_wheel_compact if compact_mode else self._txt_wheel
    wheel_hi = self._txt_wheel_compact_highlight if compact_mode else self._txt_wheel_highlight

    pos_x = int(rect.x + rect.width / 2)
    pos_y = int(rect.y + 188) if compact_mode else int(rect.y + rect.height - 10 - wheel_txt.height / 2)

    live_angle_w = self._wheel_angle_filter.update(ui_state.started and ui_state.received_since_started('carState'))
    steer_deg = float(ui_state.sm['carState'].steeringAngleDeg) * live_angle_w
    rotation = -steer_deg

    alpha = 255 * (1 - (1 - DIMMED_ICON_ALPHA) * self._status.weight(UIStatus.DISENGAGED))
    rl.draw_texture_pro(wheel_txt, rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height),
                        rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height),
                        rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2), rotation, rl.Color(wheel_color.r, wheel_color.g, wheel_color.b, int(alpha)))
    rl.draw_texture_pro(wheel_hi, rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height),
                        rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height),
                        rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2), rotation, rl.Color(255, 255, 255, int(alpha * engaged)))

    if compact_mode:
      ang_str = f"{steer_deg:+.1f}°" if ui_state.started and ui_state.received_since_started('carState') else "0.0°"
      ang_alpha = int(round(max(110.0, alpha)))
      self._draw_text_aligned(self._font_bold, ang_str, rect.x + rect.width * 0.5, rect.y + 224.0, 11, rl.Color(255, 255, 255, ang_alpha))

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the stock MAX speed indicator box (when ShowCustomHud is disabled)."""
    visible = 0 < rl.get_time() - self._set_speed_changed_time < SET_SPEED_PERSISTENCE and self._can_draw_top_icons
    engaged = 1 - self._status.weight(UIStatus.DISENGAGED)
    alpha = self._set_speed_alpha_filter.update(visible and not self._show_personality) * engaged
    personality_alpha = self._personality_alpha_filter.update(visible and self._show_personality)
    self._set_speed_alpha = max(alpha, personality_alpha)

    if personality_alpha > 1e-2:
      _draw_text(self._font_bold, tr(self._personality), rl.Vector2(rect.x + 17, rect.y + 6), FONT_SIZES.personality, personality_alpha, rect)
      _draw_text(self._font_semi_bold, tr("driving personality"), rl.Vector2(rect.x + 17, rect.y + 88), FONT_SIZES.max_speed, personality_alpha, rect)
    if alpha < 1e-2:
      return

    x = rect.x
    y = rect.y

    set_speed = self.set_speed
    if self.is_cruise_set and not ui_state.is_metric:
      set_speed *= KM_TO_MILE

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(set_speed))
    _draw_text(self._font_display, set_speed_text, rl.Vector2(x + 13 + 4, y + 3 - 8 - 3 + 4), FONT_SIZES.set_speed, alpha, rect)
    _draw_text(self._font_semi_bold, tr("MAX"), rl.Vector2(x + 25, y + FONT_SIZES.set_speed - 7 + 4), FONT_SIZES.max_speed, alpha, rect)

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, 180 - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)
