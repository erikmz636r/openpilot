"""On-screen warning graphics for spoken road hazard alerts (red light, stop sign, slowing car)."""
from __future__ import annotations

import math
import time

from openpilot.starpilot.audio.hazard_alerts import (
  HAZARD_CAR_SLOWING,
  HAZARD_GREEN_LIGHT,
  HAZARD_NONE,
  HAZARD_RED_LIGHT,
  HAZARD_STOP_SIGN,
  HazardAlertDetector,
  HazardState,
  read_hazard_alerts_enabled,
)
from openpilot.starpilot.ui.raylib import rl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached


def _rgba(r: int, g: int, b: int, a: int, alpha: float) -> rl.Color:
  return rl.Color(r, g, b, max(0, min(255, int(round(a * alpha)))))


def _draw_red_light_icon(cx: float, cy: float, size: float, alpha: float) -> None:
  """Crisp traffic-light housing with glowing red top lamp."""
  w = size * 0.56
  h = size * 0.96
  housing = rl.Rectangle(cx - w / 2, cy - h / 2, w, h)
  rl.draw_rectangle_rounded(housing, 0.30, 8, _rgba(24, 24, 28, 255, alpha))
  rl.draw_rectangle_rounded_lines_ex(housing, 0.30, 8, 3, _rgba(210, 215, 222, 230, alpha))

  lamp_r = w * 0.28
  top_y = cy - h * 0.29
  mid_y = cy
  bot_y = cy + h * 0.29

  # Glowing red top lamp
  rl.draw_circle(int(cx), int(top_y), lamp_r * 1.45, _rgba(255, 52, 52, 95, alpha))
  rl.draw_circle(int(cx), int(top_y), lamp_r, _rgba(255, 58, 48, 255, alpha))
  rl.draw_circle(int(cx - lamp_r * 0.25), int(top_y - lamp_r * 0.25), lamp_r * 0.28, _rgba(255, 200, 200, 200, alpha))

  # Dim amber & green lamps
  rl.draw_circle(int(cx), int(mid_y), lamp_r * 0.88, _rgba(90, 68, 24, 220, alpha))
  rl.draw_circle(int(cx), int(bot_y), lamp_r * 0.88, _rgba(28, 72, 44, 220, alpha))


def _draw_green_light_icon(cx: float, cy: float, size: float, alpha: float) -> None:
  """Crisp traffic-light housing with glowing green bottom lamp."""
  w = size * 0.56
  h = size * 0.96
  housing = rl.Rectangle(cx - w / 2, cy - h / 2, w, h)
  rl.draw_rectangle_rounded(housing, 0.30, 8, _rgba(24, 24, 28, 255, alpha))
  rl.draw_rectangle_rounded_lines_ex(housing, 0.30, 8, 3, _rgba(210, 215, 222, 230, alpha))

  lamp_r = w * 0.28
  top_y = cy - h * 0.29
  mid_y = cy
  bot_y = cy + h * 0.29

  # Dim red & amber lamps
  rl.draw_circle(int(cx), int(top_y), lamp_r * 0.88, _rgba(82, 28, 28, 220, alpha))
  rl.draw_circle(int(cx), int(mid_y), lamp_r * 0.88, _rgba(90, 68, 24, 220, alpha))

  # Glowing green bottom lamp
  rl.draw_circle(int(cx), int(bot_y), lamp_r * 1.45, _rgba(46, 224, 108, 105, alpha))
  rl.draw_circle(int(cx), int(bot_y), lamp_r, _rgba(42, 218, 104, 255, alpha))
  rl.draw_circle(int(cx - lamp_r * 0.25), int(bot_y - lamp_r * 0.25), lamp_r * 0.28, _rgba(205, 255, 220, 210, alpha))


def _draw_stop_sign_icon(cx: float, cy: float, size: float, alpha: float, font: rl.Font) -> None:
  """Classic red octagonal stop sign with crisp white inner border and STOP text."""
  center = rl.Vector2(cx, cy)
  r_outer = size * 0.48
  r_border = size * 0.42
  r_inner = size * 0.37
  rotation = 22.5  # flat top & bottom edges

  rl.draw_poly(center, 8, r_outer, rotation, _rgba(220, 32, 40, 255, alpha))
  rl.draw_poly(center, 8, r_border, rotation, _rgba(255, 255, 255, 245, alpha))
  rl.draw_poly(center, 8, r_inner, rotation, _rgba(214, 28, 36, 255, alpha))

  label = "STOP"
  font_size = int(size * 0.25)
  measured = measure_text_cached(font, label, font_size)
  rl.draw_text_ex(
    font,
    label,
    rl.Vector2(cx - measured.x / 2, cy - measured.y / 2),
    font_size,
    0,
    _rgba(255, 255, 255, 255, alpha),
  )


def _draw_car_slowing_icon(cx: float, cy: float, size: float, alpha: float) -> None:
  """High-contrast rear car silhouette with glowing red brake lights and warning chevrons."""
  # Warning amber chevrons above car
  for i in range(2):
    y_off = cy - size * (0.28 + i * 0.14)
    span = size * (0.22 + i * 0.08)
    thick = 4.0
    col = _rgba(255, 196, 46, 245 - i * 45, alpha)
    rl.draw_line_ex(rl.Vector2(cx - span, y_off + 7), rl.Vector2(cx, y_off - 4), thick, col)
    rl.draw_line_ex(rl.Vector2(cx, y_off - 4), rl.Vector2(cx + span, y_off + 7), thick, col)

  # Car cabin
  cab_w = size * 0.50
  cab_h = size * 0.24
  cab = rl.Rectangle(cx - cab_w / 2, cy - size * 0.08, cab_w, cab_h)
  rl.draw_rectangle_rounded(cab, 0.35, 6, _rgba(235, 240, 245, 245, alpha))

  # Car body
  body_w = size * 0.74
  body_h = size * 0.28
  body_y = cy + size * 0.08
  body = rl.Rectangle(cx - body_w / 2, body_y, body_w, body_h)
  rl.draw_rectangle_rounded(body, 0.28, 6, _rgba(235, 240, 245, 255, alpha))

  # Wheels
  wheel_w = size * 0.13
  wheel_h = size * 0.12
  wheel_y = body_y + body_h - size * 0.03
  rl.draw_rectangle_rounded(rl.Rectangle(cx - body_w * 0.42, wheel_y, wheel_w, wheel_h), 0.35, 4, _rgba(40, 44, 52, 255, alpha))
  rl.draw_rectangle_rounded(rl.Rectangle(cx + body_w * 0.42 - wheel_w, wheel_y, wheel_w, wheel_h), 0.35, 4, _rgba(40, 44, 52, 255, alpha))

  # Bright glowing red brake lights
  bl_w = size * 0.18
  bl_h = size * 0.10
  bl_y = body_y + body_h * 0.30
  for sx in (-1, 1):
    lx = cx + sx * (body_w * 0.33) - bl_w / 2
    rl.draw_circle(int(lx + bl_w / 2), int(bl_y + bl_h / 2), bl_w * 0.85, _rgba(255, 46, 46, 115, alpha))
    rl.draw_rectangle_rounded(rl.Rectangle(lx, bl_y, bl_w, bl_h), 0.4, 4, _rgba(255, 42, 42, 255, alpha))


HAZARD_SPECS = {
  HAZARD_RED_LIGHT: ("RED LIGHT", "UP AHEAD", (235, 58, 52)),
  HAZARD_STOP_SIGN: ("STOP SIGN", "AHEAD", (228, 42, 48)),
  HAZARD_CAR_SLOWING: ("CAR SLOWING", "AHEAD", (255, 178, 36)),
  HAZARD_GREEN_LIGHT: ("GREEN LIGHT", "GO", (46, 218, 108)),
}


class HazardOverlay:
  """Renders the active road-hazard warning pill on the driving screen."""

  def __init__(self) -> None:
    self._detector = HazardAlertDetector()
    self._enabled = True
    self._enabled_checked = 0.0
    self._state = HazardState()
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)

  def _is_enabled(self) -> bool:
    now = time.monotonic()
    if now - self._enabled_checked > 1.0:
      self._enabled_checked = now
      self._enabled = read_hazard_alerts_enabled(ui_state.params)
    return self._enabled

  def update(self) -> HazardState:
    enabled = self._is_enabled()
    self._state = self._detector.update_from_sm(ui_state.sm, time.monotonic_ns(), enabled=enabled)
    return self._state

  def render(self, rect: rl.Rectangle) -> None:
    state = self.update()
    if state.visual_hazard == HAZARD_NONE or state.visual_alpha <= 0.01:
      return
    spec = HAZARD_SPECS.get(state.visual_hazard)
    if spec is None:
      return

    title_raw, subtitle_raw, (ar, ag, ab) = spec
    title = tr(title_raw)
    subtitle = tr(subtitle_raw)
    alpha = state.visual_alpha

    title_size = 44
    sub_size = 28
    title_dim = measure_text_cached(self._font_bold, title, title_size)
    sub_dim = measure_text_cached(self._font_semi_bold, subtitle, sub_size)

    icon_size = 86.0
    pad_x = 30.0
    gap_x = 24.0
    text_w = max(title_dim.x, sub_dim.x)
    pill_w = pad_x + icon_size + gap_x + text_w + pad_x
    pill_h = 116.0

    # Place cleanly in upper-center below the mph readout, clear of set-speed box and bottom alerts
    pill_x = rect.x + (rect.width - pill_w) / 2.0
    pill_y = rect.y + 365.0
    pill = rl.Rectangle(pill_x, pill_y, pill_w, pill_h)

    # Dark high-contrast pill with colored accent border
    rl.draw_rectangle_rounded(pill, 0.32, 12, _rgba(18, 18, 22, 224, alpha))
    rl.draw_rectangle_rounded_lines_ex(pill, 0.32, 12, 5, _rgba(ar, ag, ab, 245, alpha))

    # Draw unmistakable hazard graphic on the left
    icon_cx = pill_x + pad_x + icon_size / 2.0
    icon_cy = pill_y + pill_h / 2.0
    if state.visual_hazard == HAZARD_RED_LIGHT:
      _draw_red_light_icon(icon_cx, icon_cy, icon_size, alpha)
    elif state.visual_hazard == HAZARD_STOP_SIGN:
      _draw_stop_sign_icon(icon_cx, icon_cy, icon_size, alpha, self._font_bold)
    elif state.visual_hazard == HAZARD_CAR_SLOWING:
      _draw_car_slowing_icon(icon_cx, icon_cy, icon_size, alpha)
    elif state.visual_hazard == HAZARD_GREEN_LIGHT:
      _draw_green_light_icon(icon_cx, icon_cy, icon_size, alpha)

    # Draw bold title + subtitle on the right
    text_x = pill_x + pad_x + icon_size + gap_x
    total_text_h = title_dim.y + 4.0 + sub_dim.y
    text_y = pill_y + (pill_h - total_text_h) / 2.0
    rl.draw_text_ex(self._font_bold, title, rl.Vector2(text_x, text_y), title_size, 0, _rgba(255, 255, 255, 255, alpha))
    rl.draw_text_ex(
      self._font_semi_bold,
      subtitle,
      rl.Vector2(text_x, text_y + title_dim.y + 4.0),
      sub_size,
      0,
      _rgba(ar, ag, ab, 240, alpha),
    )
