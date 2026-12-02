import numpy as np
import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget


class LongIndicator(Widget):
  def __init__(self):
    super().__init__()
    self._icons = [(self._texture('car', 40, 31), 96), (self._texture('distance_1', 33, 8), 123),
                   (self._texture('distance_2', 40, 9), 138), (self._texture('distance_3', 48, 10), 155)]
    self._txt_car_compact = self._texture('car', 34, 26)
    self._lit_filters = [FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps) for _ in self._icons]
    self._gap4_filters = [FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps) for _ in range(4)]
    self._lead_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._custom_alpha_filter = FirstOrderFilter(0.0, 0.08, 1 / gui_app.target_fps)
    self._alpha_filter = FirstOrderFilter(np.zeros(2), 0.05, 1 / gui_app.target_fps)
    self._status = StatusFade(0.1)
    self._txt_speed_dial = self._texture('speed_dial', 56, 48)
    self._font_bold = gui_app.font(FontWeight.BOLD)
    self._should_draw = self._has_lead = False

  @staticmethod
  def _texture(name: str, width: int, height: int) -> rl.Texture:
    return gui_app.texture(f'icons_mici/longitudinal/{name}.png', width, height, keep_aspect_ratio=False)

  def set_should_draw(self, should_draw: bool):
    self._should_draw = should_draw

  def set_has_lead(self, has_lead: bool):
    self._has_lead = has_lead

  def _render(self, rect: rl.Rectangle) -> None:
    if ui_state.show_custom_hud:
      self._render_custom_hkg(rect)
      return

    long = ui_state.has_longitudinal_control
    dial_alpha, icons_alpha = self._alpha_filter.update(np.array([not long, long]) * self._should_draw).tolist()
    disengaged = self._status.weight(UIStatus.DISENGAGED)
    dial_rect = rl.Rectangle(rect.x - 2, rect.y, rect.width, rect.height)
    self._draw_centered(self._txt_speed_dial, dial_rect, 120, (0.9 - (0.9 - DIMMED_ICON_ALPHA) * disengaged) * dial_alpha)

    live = ui_state.started and ui_state.received_since_started('selfdriveState')
    personality = ui_state.sm['selfdriveState'].personality.raw if live else ui_state.personality_param
    lit_alpha = 0.9 + (0.63 - 0.9) * disengaged
    for i, ((txt, y), f) in enumerate(zip(self._icons, self._lit_filters, strict=True)):
      lit = f.update(self._has_lead if i == 0 else i <= personality + 1)
      self._draw_centered(txt, rect, y, (0.35 + (lit_alpha - 0.35) * lit) * icons_alpha)

  def _render_custom_hkg(self, rect: rl.Rectangle) -> None:
    """Zone 7: Compact car icon + 4-stage HKG cruise gap bars + lead distance readout (m)."""
    panel_alpha = float(self._custom_alpha_filter.update(1.0 if self._should_draw else 0.0))
    if panel_alpha < 1e-2:
      return

    disengaged = self._status.weight(UIStatus.DISENGAGED)
    engaged = self._status.weight(UIStatus.ENGAGED)
    base_vis = 0.95 - 0.45 * disengaged

    # 1. Lead car icon (centered at y=84)
    lead_lit = float(self._lead_filter.update(1.0 if self._has_lead else 0.0))
    car_alpha = (0.35 + 0.60 * lead_lit) * base_vis * panel_alpha
    self._draw_centered(self._txt_car_compact, rect, 84, car_alpha)

    # 2. 4-stage HKG distance bars (y=103..133)
    live_car = ui_state.started and ui_state.received_since_started('carState')
    bars = int(ui_state.sm['carState'].cruiseState.leadDistanceBars) if live_car else 0
    if bars <= 0 and ui_state.has_longitudinal_control:
      live_sd = ui_state.started and ui_state.received_since_started('selfdriveState')
      personality = ui_state.sm['selfdriveState'].personality.raw if live_sd else ui_state.personality_param
      bars = int(personality) + 1
    bars = max(0, min(4, bars))

    cx = rect.x + rect.width / 2
    bar_widths = (24.0, 30.0, 36.0, 42.0)
    bar_h = 4.5
    for idx, bw in enumerate(bar_widths):
      by = rect.y + 103.0 + idx * 8.5
      lit = float(self._gap4_filters[idx].update(1.0 if (idx + 1) <= bars else 0.0))
      if lit > 0.02:
        r = int(round(165 - 95 * engaged))
        g = int(round(235 + 10 * engaged))
        b = int(round(190 - 60 * engaged))
        a = int(round(255 * (0.22 + 0.72 * lit) * base_vis * panel_alpha))
        col = rl.Color(r, g, b, max(0, min(255, a)))
      else:
        col = rl.Color(255, 255, 255, int(round(52 * panel_alpha)))
      bar_rect = rl.Rectangle(cx - bw / 2, by, bw, bar_h)
      rl.draw_rectangle_rounded(bar_rect, 0.85, 6, col)

    # 3. Lead vehicle distance readout (y=146)
    lead_dist_str = "--"
    dist_col = rl.Color(255, 255, 255, int(round(95 * panel_alpha)))
    if ui_state.started and ui_state.received_since_started('radarState'):
      lead_one = ui_state.sm['radarState'].leadOne
      if lead_one.present and lead_one.dRel > 0:
        lead_dist_str = f"{round(lead_one.dRel)}m"
        dist_col = rl.Color(170, 255, 195, int(round(240 * panel_alpha)))

    font_size = 11
    tsize = measure_text_cached(self._font_bold, lead_dist_str, font_size)
    tpos = rl.Vector2(cx - tsize.x / 2, rect.y + 146 - tsize.y / 2)
    rl.draw_text_ex(self._font_bold, lead_dist_str, tpos, font_size, 0, dist_col)

  @staticmethod
  def _draw_centered(texture: rl.Texture, rect: rl.Rectangle, y: float, alpha: float) -> None:
    pos = rl.Vector2(rect.x + (rect.width - texture.width) / 2, rect.y + y - texture.height / 2)
    rl.draw_texture_ex(texture, pos, 0.0, 1.0, rl.Color(255, 255, 255, max(0, min(255, round(255 * alpha)))))
