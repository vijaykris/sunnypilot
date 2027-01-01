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
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.pacifica_sla_countdown import (
  SLA_CANCEL_SHM_PATH,
  SLA_COUNTDOWN_SHM_PATH,
)
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vdot_overrides import lookup_personal_sign_mph
from openpilot.system.ui.lib.text_measure import measure_text_cached

HYBRID_PILL_HEIGHT = 34
HYBRID_PILL_FONT_SIZE = 22
HYBRID_PILL_TOP_Y = 10
HYBRID_PILL_STALE_S = 1.5

SL_SIGN_WIDTH = 60.0
SL_SIGN_HEIGHT = 66.0
SL_SIGN_NUM_SIZE = 44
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

    self._sla_countdown: dict | None = None
    self._sla_countdown_poll_t: float = 0.0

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

    if (now - self._sla_countdown_poll_t) >= 0.1:
      self._sla_countdown_poll_t = now
      try:
        raw_cd = json.loads(SLA_COUNTDOWN_SHM_PATH.read_text(encoding="utf-8"))
        ts_cd = float(raw_cd.get("t", -999.0))
        rem_cd = float(raw_cd.get("rem_s", 0.0))
        if (now - ts_cd) <= 0.6 and rem_cd > 0.0:
          self._sla_countdown = raw_cd
          # Wake mici screen from OnroadScreenOff (0% brightness) so driver always sees 3-2-1 overlay
          ui_state.reset_onroad_sleep_timer()
        else:
          self._sla_countdown = None
      except Exception:
        self._sla_countdown = None

  def try_cancel_sla_countdown(self) -> bool:
    if self._sla_countdown is None:
      return False
    try:
      tmp = SLA_CANCEL_SHM_PATH.with_suffix(".tmp")
      tmp.write_text(f"{time.monotonic():.3f}\n", encoding="utf-8")
      tmp.replace(SLA_CANCEL_SHM_PATH)
    except Exception:
      pass
    self._sla_countdown = None
    return True

  def _draw_sla_countdown_overlay(self, rect: rl.Rectangle) -> None:
    cd = self._sla_countdown
    if cd is None:
      return
    from_mph = int(cd.get("from_mph", 0))
    to_mph = int(cd.get("to_mph", 0))
    rem_s = max(0.0, float(cd.get("rem_s", 0.0)))
    total_s = max(0.1, float(cd.get("total_s", 3.0)))
    is_drop = to_mph < from_mph
    accent = rl.Color(245, 158, 11, 255) if is_drop else rl.Color(34, 197, 94, 255)

    m = 10.0
    card = rl.Rectangle(rect.x + m, rect.y + m, max(120.0, rect.width - 2.0 * m), max(120.0, rect.height - 2.0 * m))
    rl.draw_rectangle_rounded(card, 0.14, 10, rl.Color(10, 15, 28, 236))
    rl.draw_rectangle_rounded_lines_ex(card, 0.14, 10, 4.0, accent)

    pad_x = 14.0 if card.width < 320.0 else 22.0
    hdr_sz_px = 16 if card.width < 320.0 else 20
    hdr = "SPEED LIMIT ADJUST"
    rl.draw_text_ex(self._font_semi_bold, hdr, rl.Vector2(card.x + pad_x, card.y + 18.0), hdr_sz_px, 0, accent)

    # Countdown circle on the right
    badge_r = min(46.0, card.height * 0.24, card.width * 0.14)
    badge_cx = card.x + card.width - badge_r - pad_x
    badge_cy = card.y + card.height * 0.48
    rl.draw_circle(int(badge_cx), int(badge_cy), badge_r, rl.Color(accent.r, accent.g, accent.b, 48))
    rl.draw_ring(rl.Vector2(badge_cx, badge_cy), max(1.0, badge_r - 3.5), badge_r, 0, 360, 32, accent)
    num_font = max(30, min(56, int(round(badge_r * 1.2))))
    num_txt = str(max(1, int(math.ceil(rem_s))))
    nsz = measure_text_cached(self._font_bold, num_txt, num_font)
    rl.draw_text_ex(self._font_bold, num_txt, rl.Vector2(badge_cx - nsz.x / 2.0, badge_cy - nsz.y / 2.0), num_font, 0, rl.Color(255, 255, 255, 255))

    # Big "70 -> 60 mph" (or km/h when metric) readout on the left, scaled for narrow nav layout
    disp_from = int(round(from_mph * CV.MPH_TO_KPH)) if ui_state.is_metric else from_mph
    disp_to = int(round(to_mph * CV.MPH_TO_KPH)) if ui_state.is_metric else to_mph
    spd_txt = f"{disp_from} -> {disp_to}"
    max_spd_w = max(60.0, (badge_cx - badge_r - 10.0) - (card.x + pad_x))
    spd_font = 58
    ssz = measure_text_cached(self._font_bold, spd_txt, spd_font)
    while spd_font > 24 and ssz.x > max_spd_w:
      spd_font -= 4
      ssz = measure_text_cached(self._font_bold, spd_txt, spd_font)
    rl.draw_text_ex(self._font_bold, spd_txt, rl.Vector2(card.x + pad_x, badge_cy - ssz.y / 2.0 - 8.0), spd_font, 0, rl.Color(248, 250, 252, 255))
    unit_font = 18 if card.width < 320.0 else 24
    unit_txt = "km/h" if ui_state.is_metric else "mph"
    rl.draw_text_ex(self._font_medium, unit_txt, rl.Vector2(card.x + pad_x + 2.0, badge_cy + ssz.y / 2.0 - 10.0), unit_font, 0, rl.Color(148, 163, 184, 255))

    # Shrinking progress bar
    frac = max(0.0, min(1.0, rem_s / total_s))
    bar_x = card.x + pad_x
    bar_w = max(40.0, card.width - 2.0 * pad_x)
    bar_y = card.y + card.height - 54.0
    rl.draw_rectangle_rounded(rl.Rectangle(bar_x, bar_y, bar_w, 10.0), 1.0, 4, rl.Color(51, 65, 85, 220))
    if frac > 0.01:
      rl.draw_rectangle_rounded(rl.Rectangle(bar_x, bar_y, bar_w * frac, 10.0), 1.0, 4, accent)

    ftr = "SET / GAS / TAP TO CANCEL"
    ftr_font = 18
    while ftr_font > 12 and measure_text_cached(self._font_semi_bold, ftr, ftr_font).x > (card.width - 2.0 * pad_x):
      ftr_font -= 2
    rl.draw_text_ex(self._font_semi_bold, ftr, rl.Vector2(card.x + pad_x, card.y + card.height - 34.0), ftr_font, 0, rl.Color(203, 213, 225, 240))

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
    sign_w = min(SL_SIGN_WIDTH, max(44.0, rect.width - 12.0))
    sign_h = SL_SIGN_HEIGHT
    sign_x = rect.x + (rect.width - sign_w) / 2.0
    sign_y = rect.y + (rect.height - sign_h) / 2.0

    has_val = self._sl_mph > 0
    elapsed = rl.get_time() - self._sl_change_t
    is_changed = 0.0 <= elapsed < SL_CHANGE_FLASH_S
    pulse = 0.5 + 0.5 * math.sin(elapsed * 8.0) if is_changed else 0.0

    if is_changed:
      halo_rect = rl.Rectangle(sign_x - 3.5, sign_y - 3.5, sign_w + 7.0, sign_h + 7.0)
      rl.draw_rectangle_rounded(halo_rect, 0.25, 6, rl.Color(245, 158, 11, int(90 + 130 * pulse)))
      bg_color = rl.Color(255, 248, 214, 250)
      border_color = rl.Color(245, 158, 11, 255)
      border_w = 3.5
    else:
      bg_color = rl.Color(250, 250, 252, 238) if has_val else rl.Color(250, 250, 252, 165)
      border_w = 2.0
      if self._sl_is_personal:
        border_color = rl.Color(37, 99, 235, 255)
      elif self._sl_sla_active:
        border_color = rl.Color(22, 163, 74, 255)
      else:
        border_color = rl.Color(24, 24, 28, 235)

    if self._sl_overspeed and has_val:
      num_color = rl.Color(220, 38, 38, 255)
    elif self._sl_valid and has_val:
      num_color = rl.Color(15, 23, 42, 255)
    else:
      num_color = rl.Color(110, 118, 129, 255)

    sign_rect = rl.Rectangle(sign_x, sign_y, sign_w, sign_h)
    rl.draw_rectangle_rounded(sign_rect, 0.22, 6, bg_color)
    rl.draw_rectangle_rounded_lines_ex(sign_rect, 0.22, 6, border_w, border_color)

    if self._sl_is_personal:
      rl.draw_rectangle_rounded(
        rl.Rectangle(sign_x + 7.0, sign_y + 4.0, sign_w - 14.0, 4.0),
        1.0, 4, rl.Color(37, 99, 235, 255),
      )

    num_txt = str(self._sl_mph) if has_val else "--"
    font_sz = SL_SIGN_NUM_SIZE if has_val else 34
    num_sz = measure_text_cached(self._font_bold, num_txt, font_sz)
    while font_sz > 22 and num_sz.x > (sign_w - 6.0):
      font_sz -= 2
      num_sz = measure_text_cached(self._font_bold, num_txt, font_sz)
    num_x = sign_x + (sign_w - num_sz.x) / 2.0
    num_y = sign_y + (sign_h - num_sz.y) / 2.0 + (2.0 if self._sl_is_personal else 0.5)
    rl.draw_text_ex(self._font_bold, num_txt, rl.Vector2(num_x, num_y), font_sz, 0, num_color)

  def render_left_center(self, rect: rl.Rectangle, should_draw: bool) -> bool:
    if ui_state.has_longitudinal_control:
      return False
    if should_draw and ui_state.started:
      self._draw_speed_limit_sign(rect)
    return True

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)
    self.blind_spot_indicators.render(rect)
    self._draw_hybrid_hud_pill(rect)
    self._draw_sla_countdown_overlay(rect)
