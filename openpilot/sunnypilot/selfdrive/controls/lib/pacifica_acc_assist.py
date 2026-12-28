"""Pacifica Hybrid Stock-ACC + ICBM Practical Driving Assist (pure Python).

Four tightly-gated quality-of-life layers for stock Chrysler ACC with ICBM + openpilot 1.0:
  1. EV-Only Smooth Acceleration Ramp: caps ICBM cluster set speed ahead of vEgo so stock
     Chrysler ACC accelerates smoothly on electric motors instead of flooring throttle and
     firing up the cold V6 gas engine on large speed gaps (e.g. RES 20 -> 55 mph).
  2. Lead-Vanished Anti-Surge Guard: when a slower lead holding you >= 10 mph below set speed
     suddenly turns off/changes lanes and modelV2 does not see open acceleration ahead, clamps
     cluster speed near vEgo (or cancels ACC if a stop is ahead) to prevent lunging.
  3. Red-Light / Stop-Sign Coast-Cancel: on surface streets (20-56 mph, never highway > 56 mph)
     with no close lead ahead, when Scarab (modelV2) confidently predicts a full stop ahead for
     >= 0.65 s, smoothly cancels stock ACC (+ soft prompt chime) so hybrid regen starts slowing.
  4. Turn-Lane / Off-Ramp Blinker Auto-Coast: when blinking and either turning the wheel >= 22 deg
     in the blinker direction or modelV2 predicts turn deceleration on surface streets, silently
     cancels stock ACC so hybrid regen coasts cleanly into the turn (never fires on straight
     highway lane changes).

Driver always has instant override: pressing gas or brake immediately resets/suppresses all guards.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL

EV_RAMP_MODE_PATH = Path("/data/pacifica_ev_ramp_mode")
EV_RAMP_MODE_ALWAYS_POPUP = "always + popup"
EV_RAMP_MODE_RES_TRAFFIC = "res + traffic"
EV_RAMP_MODE_OFF = "off"
EV_RAMP_MODES = (
  EV_RAMP_MODE_ALWAYS_POPUP,
  EV_RAMP_MODE_RES_TRAFFIC,
  EV_RAMP_MODE_OFF,
)


def read_ev_ramp_mode(path: Path = EV_RAMP_MODE_PATH) -> str:
  try:
    val = path.read_text(encoding="utf-8").strip()
    if val in EV_RAMP_MODES:
      return val
  except Exception:
    pass
  return EV_RAMP_MODE_ALWAYS_POPUP


def write_ev_ramp_mode(mode: str, path: Path = EV_RAMP_MODE_PATH) -> None:
  if mode not in EV_RAMP_MODES:
    return
  try:
    tmp = path.with_suffix(".tmp")
    tmp.write_text(mode + "\n", encoding="utf-8")
    tmp.replace(path)
  except Exception:
    pass

# --- 1. EV-Only Smooth Acceleration Ramp ---
EV_RAMP_LEAD_MPH = 8         # Keep cluster target <= vEgo + 8 mph while ramping up
EV_RAMP_PULLDOWN_GAP_MPH = 12  # Only pull cluster down if cluster > vEgo + 12 mph (4 mph hysteresis)
EV_RAMP_STEP_HYST_MPH = 2    # Avoid 1 mph cluster chatter while climbing
EV_RAMP_FLOOR_MPH = 25       # Never hold below the 25 mph local-road SET floor
EV_RAMP_LEAD_BLOCK_M = 60.0  # Do not pull dash down while pacing a close lead (keeps dash honest)
PAC_MIN_ACC_MPH = 20

# --- 2. Lead-Vanished Anti-Surge ---
HOLD_LEAD_MAX_DREL_M = 45.0
HOLD_LEAD_MIN_GAP_MPH = 10.0
HOLD_LEAD_CONFIRM_S = 1.0
LEAD_JUMP_M = 18.0
ANTI_SURGE_DURATION_S = 4.0
ANTI_SURGE_OPEN_ROAD_DV_MS = 3.0  # modelV2 3s speed must be < vEgo + 3 m/s to hold anti-surge

# --- 3. Red-Light / Stop-Sign Coast-Cancel ---
RED_LIGHT_MIN_V_MS = 20.0 * CV.MPH_TO_MS   # 8.94 m/s
RED_LIGHT_MAX_V_MS = 56.0 * CV.MPH_TO_MS   # 25.03 m/s (surface streets only, never highway)
RED_LIGHT_LEAD_CLEAR_M = 65.0
RED_LIGHT_V7S_MAX_MS = 4.5                 # ~10 mph predicted at t ~ 7.7 s (idx 28)
RED_LIGHT_VEND_MAX_MS = 1.8                # ~4.0 mph predicted at t = 10 s (idx 32)
RED_LIGHT_DECEL_DROP_MS = 2.5              # model wants at least 2.5 m/s slower by t ~ 3.2 s (idx 18)
RED_LIGHT_CONFIRM_S = 0.65
RED_LIGHT_COOLDOWN_S = 6.0

# --- 4. Turn-Lane / Off-Ramp Blinker Auto-Coast ---
BLINKER_MIN_V_MS = 15.0 * CV.MPH_TO_MS
BLINKER_STEER_MAX_V_MS = 45.0 * CV.MPH_TO_MS  # never fire steer-based cancel on highway ramps > 45 mph
BLINKER_STEER_DEG = 28.0                      # real turn / tight ramp (highway curve lane change is < 22 deg)
BLINKER_STEER_CONFIRM_S = 0.25
BLINKER_DECEL_MAX_V_MS = 52.0 * CV.MPH_TO_MS
BLINKER_DECEL_DROP_MS = 3.5                   # ~8 mph predicted drop by t ~ 3.9 s (idx 20)
BLINKER_DECEL_V5S_MAX_MS = 12.0               # ~27 mph predicted at t ~ 5.6 s (idx 24)
BLINKER_DECEL_CONFIRM_S = 0.50
BLINKER_COOLDOWN_S = 4.0


@dataclass
class AccAssistOutput:
  cluster_speed_cap_mph: int | None = None
  popup_target_mph: int | None = None
  cancel_acc: bool = False
  soft_chime: bool = False
  reason: str = ""


class PacificaAccAssist:
  def __init__(self, dt: float = DT_CTRL, mode_path: Path = EV_RAMP_MODE_PATH) -> None:
    self.dt = dt
    self._mode_path = mode_path
    self._mode_poll_frames = 0
    self.ev_ramp_mode: str = read_ev_ramp_mode(self._mode_path)
    # Feature 1 state
    self._ev_ramp_cap_mph: int | None = None
    self._user_ramp_bypass: bool = False
    # Feature 2 state
    self._holding_lead_s: float = 0.0
    self._prev_lead_present: bool = False
    self._prev_lead_drel: float = 999.0
    self._anti_surge_timer_s: float = 0.0
    self._anti_surge_cap_mph: int | None = None
    # Feature 3 state
    self._red_light_s: float = 0.0
    self._red_light_cooldown_s: float = 0.0
    # Feature 4 state
    self._blinker_steer_s: float = 0.0
    self._blinker_decel_s: float = 0.0
    self._blinker_cooldown_s: float = 0.0

  def reset(self) -> None:
    self._ev_ramp_cap_mph = None
    self._user_ramp_bypass = False
    self._holding_lead_s = 0.0
    self._prev_lead_present = False
    self._prev_lead_drel = 999.0
    self._anti_surge_timer_s = 0.0
    self._anti_surge_cap_mph = None
    self._red_light_s = 0.0
    self._blinker_steer_s = 0.0
    self._blinker_decel_s = 0.0

  @staticmethod
  def _extract_model_profile(
    model_v_x: list[float] | tuple[float, ...] | None,
    model_x: list[float] | tuple[float, ...] | None,
  ) -> tuple[float, float, float, float, float, float] | None:
    if not model_v_x or not model_x or len(model_v_x) < 33 or len(model_x) < 33:
      return None
    # ModelConstants.T_IDXS: idx 18 (~3.2s), 20 (~3.9s), 24 (~5.6s), 28 (~7.7s), 32 (10.0s)
    return (
      float(model_v_x[18]),
      float(model_v_x[20]),
      float(model_v_x[24]),
      float(model_v_x[28]),
      float(model_v_x[32]),
      float(model_x[32]),
    )

  def update_step(
    self,
    *,
    enabled: bool,
    is_metric: bool,
    v_ego: float,
    v_target_mph: int,
    v_cluster_mph: int,
    gas_pressed: bool,
    brake_pressed: bool,
    standstill: bool,
    left_blinker: bool,
    right_blinker: bool,
    steer_angle_deg: float,
    lead_present: bool,
    lead_drel: float,
    model_v_x: list[float] | tuple[float, ...] | None,
    model_x: list[float] | tuple[float, ...] | None,
    user_speed_button: bool = False,
  ) -> AccAssistOutput:
    self._mode_poll_frames += 1
    if self._mode_poll_frames >= int(1.0 / self.dt):
      self._mode_poll_frames = 0
      self.ev_ramp_mode = read_ev_ramp_mode(self._mode_path)

    self._red_light_cooldown_s = max(0.0, self._red_light_cooldown_s - self.dt)
    self._blinker_cooldown_s = max(0.0, self._blinker_cooldown_s - self.dt)

    if not enabled or is_metric or brake_pressed or gas_pressed:
      self.reset()
      return AccAssistOutput()

    if user_speed_button:
      # Driver tapped +/- directly -> release anti-surge hold immediately;
      # in "res + traffic" mode also bypass EV ramp until caught up so dash shows target directly.
      self._anti_surge_timer_s = 0.0
      self._anti_surge_cap_mph = None
      if self.ev_ramp_mode == EV_RAMP_MODE_RES_TRAFFIC:
        self._user_ramp_bypass = True
        self._ev_ramp_cap_mph = None

    v_ego_mph = v_ego * CV.MS_TO_MPH
    profile = self._extract_model_profile(model_v_x, model_x)

    # ------------------------------------------------------------------
    # Feature 4: Turn-Lane / Off-Ramp Blinker Auto-Coast
    # ------------------------------------------------------------------
    blinking = left_blinker or right_blinker
    if blinking and not standstill and v_ego >= BLINKER_MIN_V_MS and self._blinker_cooldown_s <= 0.0:
      # Path A: Steering into a real turn in the same direction as the blinker (surface streets <= 45 mph)
      turning_into_blinker = (
        v_ego <= BLINKER_STEER_MAX_V_MS
        and (
          (left_blinker and steer_angle_deg >= BLINKER_STEER_DEG)
          or (right_blinker and steer_angle_deg <= -BLINKER_STEER_DEG)
        )
      )
      if turning_into_blinker:
        self._blinker_steer_s += self.dt
      else:
        self._blinker_steer_s = 0.0

      # Path B: Surface-street blinker + Scarab predicts turn deceleration
      if profile is not None and v_ego <= BLINKER_DECEL_MAX_V_MS:
        _v3s, v4s, v5s, _v7s, _vend, _xend = profile
        if v4s < (v_ego - BLINKER_DECEL_DROP_MS) and v5s < BLINKER_DECEL_V5S_MAX_MS:
          self._blinker_decel_s += self.dt
        else:
          self._blinker_decel_s = 0.0
      else:
        self._blinker_decel_s = 0.0

      if self._blinker_steer_s >= BLINKER_STEER_CONFIRM_S or self._blinker_decel_s >= BLINKER_DECEL_CONFIRM_S:
        self._blinker_cooldown_s = BLINKER_COOLDOWN_S
        self.reset()
        return AccAssistOutput(cancel_acc=True, soft_chime=False, reason="blinker_turn_coast")
    else:
      self._blinker_steer_s = 0.0
      self._blinker_decel_s = 0.0

    # ------------------------------------------------------------------
    # Feature 3: Red-Light / Stop-Sign Coast-Cancel (surface streets only)
    # ------------------------------------------------------------------
    no_close_lead = (not lead_present) or (lead_drel > RED_LIGHT_LEAD_CLEAR_M)
    max_stop_dist_m = max(65.0, min(115.0, v_ego * 5.0))
    if (
      profile is not None
      and not standstill
      and not blinking
      and abs(steer_angle_deg) < 20.0
      and no_close_lead
      and RED_LIGHT_MIN_V_MS <= v_ego <= RED_LIGHT_MAX_V_MS
      and self._red_light_cooldown_s <= 0.0
    ):
      v3s, _v4s, _v5s, v7s, vend, xend = profile
      stop_predicted = (
        v7s < RED_LIGHT_V7S_MAX_MS
        and vend < RED_LIGHT_VEND_MAX_MS
        and xend < max_stop_dist_m
        and v3s < (v_ego - RED_LIGHT_DECEL_DROP_MS)
      )
      if stop_predicted:
        self._red_light_s += self.dt
        if self._red_light_s >= RED_LIGHT_CONFIRM_S:
          self._red_light_cooldown_s = RED_LIGHT_COOLDOWN_S
          self.reset()
          return AccAssistOutput(cancel_acc=True, soft_chime=True, reason="red_light_coast")
      else:
        self._red_light_s = 0.0
    else:
      self._red_light_s = 0.0

    # ------------------------------------------------------------------
    # Feature 2: Lead-Vanished Anti-Surge Guard
    # ------------------------------------------------------------------
    holding_lead_now = (
      lead_present
      and lead_drel <= HOLD_LEAD_MAX_DREL_M
      and (v_target_mph - v_ego_mph) >= HOLD_LEAD_MIN_GAP_MPH
    )
    lead_vanished = (
      self._holding_lead_s >= HOLD_LEAD_CONFIRM_S
      and (
        (not lead_present and self._prev_lead_present)
        or (lead_present and self._prev_lead_present and (lead_drel - self._prev_lead_drel) >= LEAD_JUMP_M)
      )
    )

    if lead_vanished and profile is not None:
      v3s, _v4s, _v5s, v7s, vend, xend = profile
      if v7s < RED_LIGHT_V7S_MAX_MS and vend < RED_LIGHT_VEND_MAX_MS and xend < max_stop_dist_m and v_ego <= RED_LIGHT_MAX_V_MS:
        self._red_light_cooldown_s = RED_LIGHT_COOLDOWN_S
        self.reset()
        return AccAssistOutput(cancel_acc=True, soft_chime=True, reason="lead_vanished_stop")
      if v3s < (v_ego + ANTI_SURGE_OPEN_ROAD_DV_MS):
        self._anti_surge_timer_s = ANTI_SURGE_DURATION_S
        self._anti_surge_cap_mph = max(PAC_MIN_ACC_MPH, int(round(v_ego_mph)))

    if holding_lead_now:
      self._holding_lead_s = min(self._holding_lead_s + self.dt, 5.0)
    else:
      self._holding_lead_s = 0.0

    self._prev_lead_present = lead_present
    self._prev_lead_drel = lead_drel if lead_present else 999.0

    if self._anti_surge_timer_s > 0.0:
      self._anti_surge_timer_s = max(0.0, self._anti_surge_timer_s - self.dt)
      if profile is not None and profile[0] > (v_ego + ANTI_SURGE_OPEN_ROAD_DV_MS + 1.0):
        # Road opened up cleanly ahead -> release anti-surge into smooth EV ramp
        self._anti_surge_timer_s = 0.0
        self._anti_surge_cap_mph = None
      elif self._anti_surge_timer_s <= 0.0:
        self._anti_surge_cap_mph = None

    # ------------------------------------------------------------------
    # Feature 1: EV-Only Smooth Acceleration Ramp (open-road only, dash-honest)
    # ------------------------------------------------------------------
    ev_cap: int | None = None
    pacing_close_lead = lead_present and lead_drel < EV_RAMP_LEAD_BLOCK_M
    if self._user_ramp_bypass and (v_target_mph - v_ego_mph) <= EV_RAMP_LEAD_MPH:
      self._user_ramp_bypass = False

    ev_ramp_allowed = (
      self.ev_ramp_mode != EV_RAMP_MODE_OFF
      and not (self.ev_ramp_mode == EV_RAMP_MODE_RES_TRAFFIC and self._user_ramp_bypass)
      and not pacing_close_lead
      and v_target_mph > EV_RAMP_FLOOR_MPH
    )
    if ev_ramp_allowed:
      desired_cap = max(EV_RAMP_FLOOR_MPH, int(math.ceil(v_ego_mph + EV_RAMP_LEAD_MPH)))
      if desired_cap >= v_target_mph:
        self._ev_ramp_cap_mph = None
      elif self._ev_ramp_cap_mph is None:
        # Engage EV ramp when accelerating in open air with a large speed gap
        if (v_target_mph - v_ego_mph) > EV_RAMP_PULLDOWN_GAP_MPH or (v_cluster_mph - v_ego_mph) > EV_RAMP_PULLDOWN_GAP_MPH:
          self._ev_ramp_cap_mph = min(v_target_mph, desired_cap)
      else:
        # Climb smoothly as vEgo rises; pull down only if cluster/cap gets > 12 mph ahead
        if desired_cap >= self._ev_ramp_cap_mph + EV_RAMP_STEP_HYST_MPH:
          self._ev_ramp_cap_mph = min(v_target_mph, desired_cap)
        elif self._ev_ramp_cap_mph > int(math.ceil(v_ego_mph + EV_RAMP_PULLDOWN_GAP_MPH)):
          self._ev_ramp_cap_mph = min(v_target_mph, desired_cap)
        self._ev_ramp_cap_mph = min(self._ev_ramp_cap_mph, v_target_mph)
      ev_cap = self._ev_ramp_cap_mph
    else:
      self._ev_ramp_cap_mph = None

    # Combine caps (Anti-Surge takes priority if stricter than EV Ramp)
    caps = [c for c in (ev_cap, self._anti_surge_cap_mph) if c is not None]
    final_cap = min(caps) if caps else None
    reason = "anti_surge" if (self._anti_surge_cap_mph is not None and final_cap == self._anti_surge_cap_mph) else (
      "ev_ramp" if final_cap is not None else ""
    )
    popup_target = (
      v_target_mph
      if (self.ev_ramp_mode == EV_RAMP_MODE_ALWAYS_POPUP and reason == "ev_ramp" and final_cap is not None and final_cap < v_target_mph)
      else None
    )
    return AccAssistOutput(
      cluster_speed_cap_mph=final_cap,
      popup_target_mph=popup_target,
      cancel_acc=False,
      soft_chime=False,
      reason=reason,
    )
