"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import time
import raylib_nb as rl

from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators import BlindSpotIndicators
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.pacifica_acc_assist import (
  HYBRID_HUD_MODE_ON,
  HYBRID_HUD_SHM_PATH,
  read_hybrid_hud_mode,
)
from openpilot.system.ui.lib.text_measure import measure_text_cached

HYBRID_PILL_HEIGHT = 34
HYBRID_PILL_FONT_SIZE = 22
HYBRID_PILL_TOP_Y = 10
HYBRID_PILL_STALE_S = 1.5


class HudRendererSP(HudRenderer):
  def __init__(self):
    super().__init__()
    self.blind_spot_indicators = BlindSpotIndicators()
    self._sp_engaged: bool = False
    self._hybrid_hud_enabled: bool = True
    self._hybrid_hud_mode_poll_t: float = 0.0
    self._hybrid_hud_data_poll_t: float = 0.0
    self._hybrid_hud_data: dict | None = None

  def _update_state(self) -> None:
    super()._update_state()
    self.blind_spot_indicators.update()

    sp_engaged = ui_state.engaged
    if sp_engaged != self._sp_engaged:
      self._chestnut_fade_time = rl.get_time() if sp_engaged else 0
    self._sp_engaged = sp_engaged

    now = time.monotonic()
    if now - self._hybrid_hud_mode_poll_t >= 1.0:
      self._hybrid_hud_mode_poll_t = now
      self._hybrid_hud_enabled = read_hybrid_hud_mode() == HYBRID_HUD_MODE_ON

    if self._hybrid_hud_enabled and (now - self._hybrid_hud_data_poll_t) >= 0.2:
      self._hybrid_hud_data_poll_t = now
      try:
        raw = json.loads(HYBRID_HUD_SHM_PATH.read_text(encoding="utf-8"))
        ts = float(raw.get("t", -999.0))
        if (now - ts) <= HYBRID_PILL_STALE_S:
          self._hybrid_hud_data = raw
        else:
          self._hybrid_hud_data = None
      except Exception:
        self._hybrid_hud_data = None

  def _draw_hybrid_hud_pill(self, rect: rl.Rectangle) -> None:
    if not self._hybrid_hud_enabled or not self._can_draw_top_icons or self._hybrid_hud_data is None:
      return
    kw = float(self._hybrid_hud_data.get("kw", 0.0))
    soc = self._hybrid_hud_data.get("soc")
    rpm = int(self._hybrid_hud_data.get("rpm", 0))
    pad = bool(self._hybrid_hud_data.get("pad", False))
    soc_txt = f"  {int(soc)}%" if soc is not None else ""
    kw_i = int(round(kw))

    if rpm >= 400:
      accent = rl.Color(255, 75, 75, 255)
      label = f"V6 {rpm}{soc_txt}"
      bar_frac = 1.0
    elif pad and kw <= 0.0:
      accent = rl.Color(255, 95, 45, 255)
      label = f"{kw_i}kW PAD{soc_txt}"
      bar_frac = min(1.0, abs(kw) / 40.0)
    elif kw <= -2.0:
      accent = rl.Color(40, 225, 110, 255)
      label = f"{kw_i}kW REGEN{soc_txt}"
      bar_frac = min(1.0, abs(kw) / 40.0)
    elif kw >= 50.0:
      accent = rl.Color(255, 185, 35, 255)
      label = f"{kw_i}kW{soc_txt}"
      bar_frac = min(1.0, max(0.0, kw) / 70.0)
    else:
      accent = rl.Color(60, 210, 255, 255)
      label = f"{kw_i}kW{soc_txt}"
      bar_frac = min(1.0, max(0.0, kw) / 70.0)

    text_sz = measure_text_cached(self._font_semi_bold, label, HYBRID_PILL_FONT_SIZE)
    pill_w = max(96.0, text_sz.x + 34.0)
    pill_x = rect.x + (rect.width - pill_w) / 2.0
    pill_y = rect.y + HYBRID_PILL_TOP_Y
    pill_rect = rl.Rectangle(pill_x, pill_y, pill_w, HYBRID_PILL_HEIGHT)

    rl.draw_rectangle_rounded(pill_rect, 0.5, 8, rl.Color(0, 0, 0, 175))
    rl.draw_circle(int(pill_x + 13), int(pill_y + HYBRID_PILL_HEIGHT / 2.0 - 1), 5, accent)
    tx = pill_x + 24.0
    ty = pill_y + (HYBRID_PILL_HEIGHT - text_sz.y) / 2.0 - 1.5
    rl.draw_text_ex(self._font_semi_bold, label, rl.Vector2(tx, ty), HYBRID_PILL_FONT_SIZE, 0, rl.Color(255, 255, 255, 240))

    # Thin 3 px live EV power/regen bar along the inside bottom edge
    bar_max_w = pill_w - 22.0
    bar_w = max(0.0, bar_max_w * bar_frac)
    if bar_w > 1.0:
      rl.draw_rectangle_rounded(
        rl.Rectangle(pill_x + 11.0, pill_y + HYBRID_PILL_HEIGHT - 5.0, bar_w, 3.0),
        1.0, 4, accent,
      )

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)
    self.blind_spot_indicators.render(rect)
    self._draw_hybrid_hud_pill(rect)
