"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import math
import time
import raylib_nb as rl

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators import BlindSpotIndicators
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.pacifica_acc_assist import (
  HYBRID_HUD_MODE_ON,
  HYBRID_HUD_SHM_PATH,
  read_hybrid_hud_mode,
)
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode as SpeedLimitMode
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_overrides import lookup_personal_sign_mph
from openpilot.system.ui.lib.text_measure import measure_text_cached

HYBRID_PILL_HEIGHT = 34
HYBRID_PILL_FONT_SIZE = 22
HYBRID_PILL_TOP_Y = 10
HYBRID_PILL_STALE_S = 1.5

SL_SIGN_WIDTH = 50.0
SL_SIGN_HEIGHT = 56.0
SL_SIGN_LABEL_SIZE = 11
SL_SIGN_NUM_SIZE = 28
SL_CHANGE_FLASH_S = 4.0


class HudRendererSP(HudRenderer):
  def __init__(self):
    super().__init__()
    self.blind_spot_indicators = BlindSpotIndicators()
    self._sp_engaged: bool = False
    self._hybrid_hud_enabled: bool = True
    self._hybrid_hud_mode_poll_t: float = 0.0
    self._hybrid_hud_data_poll_t: float = 0.0
    self._hybrid_hud_data: dict | None = None
    self._hybrid_pill_right_x: float = 0.0

    self._sl_mph: int = 0
    self._sl_prev_mph: int = 0
    self._sl_initialized: bool = False
    self._sl_change_t: float = -99.0
    self._sl_valid: bool = False
    self._sl_overspeed: bool = False
    self._sl_sla_active: bool = False
    self._sl_is_personal: bool = False
    self._sl_personal_poll_t: float = 0.0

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

    sm = ui_state.sm
    if ui_state.received_since_started("longitudinalPlanSP") or sm.recv_frame["longitudinalPlanSP"] > 0:
      try:
        lp_sp = sm["longitudinalPlanSP"]
        resolver = lp_sp.speedLimit.resolver
        assist = lp_sp.speedLimit.assist
        speed_conv = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
        has_limit = bool(resolver.speedLimitValid or resolver.speedLimitLastValid)
        raw_limit = resolver.speedLimit if resolver.speedLimitValid else resolver.speedLimitLast
        self._sl_mph = int(round(raw_limit * speed_conv)) if (has_limit and raw_limit > 0) else 0
        if not self._sl_initialized:
          self._sl_prev_mph = self._sl_mph
          self._sl_initialized = True
        elif self._sl_mph != self._sl_prev_mph:
          self._sl_prev_mph = self._sl_mph
          self._sl_change_t = rl.get_time()
        self._sl_valid = bool(resolver.speedLimitValid and resolver.speedLimit > 0)
        limit_final = resolver.speedLimitFinalLast * speed_conv
        warn_on = ui_state.speed_limit_mode is not None and ui_state.speed_limit_mode >= SpeedLimitMode.warning
        self._sl_overspeed = bool(has_limit and warn_on and round(self.speed) > round(limit_final))
        self._sl_sla_active = bool(assist.active)
      except Exception:
        self._sl_mph = 0
        self._sl_valid = False
        self._sl_overspeed = False
        self._sl_sla_active = False

    if (now - self._sl_personal_poll_t) >= 1.0:
      self._sl_personal_poll_t = now
      is_personal = False
      try:
        gps = None
        for svc in ("gpsLocationExternal", "gpsLocation"):
          if sm.recv_frame[svc] > 0 and sm[svc].hasFix:
            gps = sm[svc]
            break
        if gps is not None and not (abs(gps.latitude) < 1.0 and abs(gps.longitude) < 1.0):
          road_name = ""
          if sm.recv_frame["liveMapDataSP"] > 0:
            road_name = str(getattr(sm["liveMapDataSP"], "roadName", "") or "")
          personal_mph = lookup_personal_sign_mph(
            float(gps.latitude),
            float(gps.longitude),
            heading_deg=float(getattr(gps, "bearingDeg", 0.0)),
            road_name=road_name,
          )
          is_personal = personal_mph is not None
      except Exception:
        is_personal = False
      self._sl_is_personal = is_personal

  def _draw_hybrid_hud_pill(self, rect: rl.Rectangle) -> None:
    self._hybrid_pill_right_x = 0.0
    if not self._hybrid_hud_enabled or not self._can_draw_top_icons or self._hybrid_hud_data is None:
      return
    kw = float(self._hybrid_hud_data.get("kw", 0.0))
    pad = bool(self._hybrid_hud_data.get("pad", False))
    if not (pad and kw <= 0.0 and self.speed >= 2.0):
      return

    accent = rl.Color(255, 95, 45, 255)
    label = "PAD"
    text_sz = measure_text_cached(self._font_semi_bold, label, HYBRID_PILL_FONT_SIZE)
    pill_w = max(86.0, text_sz.x + 34.0)
    pill_x = rect.x + (rect.width - pill_w) / 2.0
    pill_y = rect.y + HYBRID_PILL_TOP_Y
    pill_rect = rl.Rectangle(pill_x, pill_y, pill_w, HYBRID_PILL_HEIGHT)
    self._hybrid_pill_right_x = pill_x + pill_w

    rl.draw_rectangle_rounded(pill_rect, 0.5, 8, rl.Color(0, 0, 0, 185))
    rl.draw_circle(int(pill_x + 13), int(pill_y + HYBRID_PILL_HEIGHT / 2.0 - 1), 5, accent)
    tx = pill_x + 24.0
    ty = pill_y + (HYBRID_PILL_HEIGHT - text_sz.y) / 2.0 - 1.5
    rl.draw_text_ex(self._font_semi_bold, label, rl.Vector2(tx, ty), HYBRID_PILL_FONT_SIZE, 0, rl.Color(255, 255, 255, 245))

    # Thin 3 px orange underline accent
    bar_w = max(0.0, pill_w - 22.0)
    if bar_w > 1.0:
      rl.draw_rectangle_rounded(
        rl.Rectangle(pill_x + 11.0, pill_y + HYBRID_PILL_HEIGHT - 5.0, bar_w, 3.0),
        1.0, 4, accent,
      )

  def _draw_speed_limit_sign(self, rect: rl.Rectangle) -> None:
    if not self._can_draw_top_icons:
      return
    if rect.width < 220:
      return

    sign_w = SL_SIGN_WIDTH
    sign_h = SL_SIGN_HEIGHT
    sign_y = rect.y + HYBRID_PILL_TOP_Y
    sign_x = rect.x + rect.width - 46.0 - sign_w

    if self._hybrid_pill_right_x > 0.0 and sign_x < self._hybrid_pill_right_x + 6.0:
      alt_x = rect.x + rect.width - 10.0 - sign_w
      if alt_x < self._hybrid_pill_right_x + 4.0:
        return
      sign_x = alt_x

    has_val = self._sl_mph > 0
    elapsed = rl.get_time() - self._sl_change_t
    is_changed = 0.0 <= elapsed < SL_CHANGE_FLASH_S
    pulse = 0.5 + 0.5 * math.sin(elapsed * 8.0) if is_changed else 0.0

    if is_changed:
      halo_rect = rl.Rectangle(sign_x - 4.0, sign_y - 4.0, sign_w + 8.0, sign_h + 8.0)
      rl.draw_rectangle_rounded(halo_rect, 0.25, 6, rl.Color(245, 158, 11, int(90 + 130 * pulse)))
      bg_color = rl.Color(255, 248, 214, 250)
      border_color = rl.Color(245, 158, 11, 255)
      lbl_color = rl.Color(180, 83, 9, 255)
      lbl_txt = "MY" if self._sl_is_personal else "NEW"
      border_w = 3.5
    else:
      bg_color = rl.Color(250, 250, 252, 238) if has_val else rl.Color(250, 250, 252, 165)
      border_w = 2.0
      if self._sl_is_personal:
        border_color = rl.Color(37, 99, 235, 255)
        lbl_color = rl.Color(37, 99, 235, 255)
        lbl_txt = "MY"
      elif self._sl_sla_active:
        border_color = rl.Color(22, 163, 74, 255)
        lbl_color = rl.Color(51, 65, 85, 255)
        lbl_txt = "LIMIT"
      else:
        border_color = rl.Color(24, 24, 28, 235)
        lbl_color = rl.Color(51, 65, 85, 255)
        lbl_txt = "LIMIT"

    if self._sl_overspeed and has_val:
      num_color = rl.Color(220, 38, 38, 255)
    elif self._sl_valid and has_val:
      num_color = rl.Color(15, 23, 42, 255)
    else:
      num_color = rl.Color(110, 118, 129, 255)

    sign_rect = rl.Rectangle(sign_x, sign_y, sign_w, sign_h)
    rl.draw_rectangle_rounded(sign_rect, 0.22, 6, bg_color)
    rl.draw_rectangle_rounded_lines_ex(sign_rect, 0.22, 6, border_w, border_color)

    lbl_sz = measure_text_cached(self._font_bold, lbl_txt, SL_SIGN_LABEL_SIZE)
    lbl_x = sign_x + (sign_w - lbl_sz.x) / 2.0
    lbl_y = sign_y + 7.0
    rl.draw_text_ex(self._font_bold, lbl_txt, rl.Vector2(lbl_x, lbl_y), SL_SIGN_LABEL_SIZE, 0, lbl_color)

    num_txt = str(self._sl_mph) if has_val else "--"
    num_sz = measure_text_cached(self._font_bold, num_txt, SL_SIGN_NUM_SIZE)
    num_x = sign_x + (sign_w - num_sz.x) / 2.0
    num_y = sign_y + 21.0
    rl.draw_text_ex(self._font_bold, num_txt, rl.Vector2(num_x, num_y), SL_SIGN_NUM_SIZE, 0, num_color)

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)
    self.blind_spot_indicators.render(rect)
    self._draw_hybrid_hud_pill(rect)
    self._draw_speed_limit_sign(rect)
